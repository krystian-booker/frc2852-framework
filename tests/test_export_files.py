"""STEP, STL, 3MF and DXF files, opened again and compared with sizes worked out by hand."""

from __future__ import annotations

import math
import os
import subprocess
import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import ClassVar

import numpy as np
import pytest
import trimesh
from ezdxf.filemanagement import readfile

from frccad.core.assembly import Assembly, Joint
from frccad.core.features import Hole
from frccad.core.frames import Frame
from frccad.core.part import Mirrored, Origin, Part
from frccad.export import step
from frccad.export.dxf import flat_profile, write_dxf
from frccad.export.meshes import write_3mf, write_stl
from frccad.export.reports import MANIFEST, write_part_files
from frccad.export.step import ExportError, read_step, write_part_step, write_step
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.units import inch


@dataclass(eq=False, kw_only=True)
class Corner(Part):
    """An L-shaped print: 40 x 20 x 5 base with a 5 x 20 x 25 wall. 4000 + 2500 = 6500 mm^3."""

    default_origin: ClassVar[Origin] = Origin.PRINTED

    def interfaces(self):
        return {}

    def build(self, lod):
        from build123d import Box, Pos

        return Pos(20, 10, 2.5) * Box(40, 20, 5) + Pos(2.5, 10, 17.5) * Box(5, 20, 25)


@dataclass(eq=False, kw_only=True)
class TwoPieces(Part):
    """One bought item that comes as two separate solids."""

    def interfaces(self):
        return {}

    def build(self, lod):
        from build123d import Box, Compound, Pos

        return Compound([Box(10, 10, 10), Pos(50, 0, 0) * Box(10, 10, 20)])


def side_plate() -> Plate:
    """120 x 80 with 10 mm corners, a triangular cutout, and one hole of each kind."""
    plate = Plate(
        thickness=6, size=(120, 80), corner_radius=10, cutouts=(((-40, -20), (-20, -20), (-20, 10)),),
        part_id="S-1", name="side plate",
    )  # fmt: skip
    plate.drill("top", 40, 25, hole=Hole(5))
    plate.drill("top", 0, 0, hole=Hole(22))
    plate.drill("top", 40, -25, hole=Hole(4, thread="10-32"))
    # Y reads mirrored on the bottom face, so this one is at (10, 30) seen from the top.
    plate.drill("bottom", 10, -30, hole=Hole(6, depth=2))
    return plate


def lift() -> Assembly:
    """A rail with a carriage that slides, and one arm design used twice."""
    a = Assembly("lift")
    rail = RectTube(length=300, part_id="L-1", name="rail")
    rail.drill("top", 50)
    base = a.add(rail, "rail", at=Frame.identity())
    slider = a.add(RectTube(length=200, height=inch(1), color="#cc2222"), "slider")
    raising = Joint("raise", "prismatic", 0, 400)
    a.mount(slider["bottom"].shifted(x=100), base["top"].shifted(x=150), joint=raising)
    arm = Assembly("arm")
    hub = arm.add(Plate(thickness=10, size=(40, 30), name="hub é"), "hub", at=Frame.identity())
    arm.add(HexShaft(length=250), "rod", at=Frame.at(z=10))
    arm.expose("base", hub["bottom"])
    a.mount(a.add(arm, "arm_a")["base"], slider["left"].shifted(x=20))
    a.mount(a.add(arm, "arm_b")["base"], slider["right"].shifted(x=20))
    return a


# STEP -------------------------------------------------------------------------------------------------


def test_a_step_assembly_keeps_names_tree_colours_and_places(tmp_path):
    a = lift()
    pose = {"raise": 100.0}
    done = write_step(a, tmp_path / "lift.step", pose=pose)
    found = {p.path: p for p in read_step(done.path)}
    assert set(found) == {"rail", "slider", "arm_a/hub", "arm_a/rod", "arm_b/hub", "arm_b/rod"}
    assert found["rail"].product == "L-1 rail"
    assert found["arm_a/hub"].product == found["arm_b/hub"].product == "hub é"
    # Tube: 25.4 x 50.8 outside, 19.05 x 44.45 inside, less one 5 mm hole through two 3.175 mm walls.
    tube = (25.4 * 50.8 - 19.05 * 44.45) * 300 - math.pi * 2.5**2 * 2 * 3.175
    assert found["rail"].volume == pytest.approx(tube, rel=1e-6)
    assert found["arm_a/hub"].volume == pytest.approx(40 * 30 * 10)
    # The slider rests on the rail's top at z = 25.4, raised 100, and is 25.4 tall.
    assert found["slider"].center == pytest.approx((150, 0, 25.4 + 100 + 12.7), abs=1e-6)
    # Arms stick out sideways from y = 12.7: the hub is 10 thick, then the rod is 250 long.
    assert found["arm_a/rod"].center == pytest.approx((70, 12.7 + 10 + 125, 138.1), abs=1e-6)
    assert found["arm_b/rod"].center == pytest.approx((70, -12.7 - 10 - 125, 138.1), abs=1e-6)
    red, green, blue = found["slider"].color
    assert red > 3 * green
    assert green == pytest.approx(blue)
    assert any("joints" in text for text in done.lost)
    assert done.parts == 6


def test_another_program_reads_the_step_in_millimetres(tmp_path):
    from build123d import import_step

    path = write_step(lift(), tmp_path / "lift.step").path
    shape = import_step(path)
    size = shape.bounding_box().size
    # Across both arms: 25.4 of tube, two 10 mm hubs and two 250 mm rods.
    assert size.Y == pytest.approx(25.4 + 2 * 260, abs=1e-3)
    assert size.X == pytest.approx(300, abs=1e-3)
    assert len(shape.solids()) == 6


def test_a_design_used_twice_is_stored_once(tmp_path):
    text = write_step(lift(), tmp_path / "lift.step").path.read_text()
    assert text.count("MANIFOLD_SOLID_BREP(") == 4  # rail, slider, hub, rod
    assert text.count("NEXT_ASSEMBLY_USAGE_OCCURRENCE(") == 6  # 4 in the lift, 2 in the arm


def test_a_part_made_of_two_solids_stays_one_item(tmp_path):
    a = Assembly("kit")
    a.add(TwoPieces(), "pair", at=Frame.at(z=5))
    [pair] = read_step(write_step(a, tmp_path / "kit.step").path)
    assert (pair.path, pair.solids) == ("pair", 2)
    assert pair.volume == pytest.approx(3000)
    [alone] = read_step(write_part_step(TwoPieces(), tmp_path / "pair.step").path)
    assert (alone.solids, alone.volume) == (2, pytest.approx(3000))


def test_a_file_that_reads_back_wrong_is_refused_and_removed(tmp_path, monkeypatch):
    real = step.read_step

    def one_part_lost(path):
        return real(path)[1:]

    monkeypatch.setattr(step, "read_step", one_part_lost)
    with pytest.raises(ExportError, match="rail"):
        write_step(lift(), tmp_path / "lift.step")
    assert list(tmp_path.iterdir()) == []


# Meshes for printing ----------------------------------------------------------------------------------


def _loaded(path) -> trimesh.Trimesh:
    """The file as another program reads it."""
    if path.suffix == ".stl":
        mesh = trimesh.load(path)
        mesh.merge_vertices()
        return mesh
    mesh = _model(path).GetMeshObjects()
    assert mesh.MoveNext()
    found = mesh.GetCurrentMeshObject()
    points = [tuple(v.Coordinates) for v in found.GetVertices()]
    return trimesh.Trimesh(points, [tuple(t.Indices) for t in found.GetTriangleIndices()], process=False)


def _model(path):
    """A 3MF opened with the 3MF Consortium's own library, which rejects anything out of standard."""
    from lib3mf import get_wrapper

    model = get_wrapper().CreateModel()
    reader = model.QueryReader("3mf")
    reader.SetStrictModeActive(True)
    reader.ReadFromFile(str(path))
    assert reader.GetWarningCount() == 0
    return model


@pytest.mark.parametrize("write", [write_stl, write_3mf])
def test_a_printed_part_is_closed_and_the_right_size(tmp_path, write):
    done = write(Corner(name="corner & <co>"), tmp_path / f"corner.{write.__name__[-3:]}")
    mesh = _loaded(done.path)
    assert mesh.is_watertight
    assert mesh.volume == pytest.approx(6500, rel=1e-6)
    assert mesh.extents == pytest.approx((40, 20, 30))
    assert done.lost


def test_round_holes_stay_round(tmp_path):
    plate = Plate(thickness=5, size=(30, 30), name="ring")
    plate.drill("top", 0, 0, hole=Hole(10))
    mesh = trimesh.load(write_stl(plate, tmp_path / "ring.stl").path)
    around = np.hypot(mesh.vertices[:, 0], mesh.vertices[:, 1])
    hole = around[around < 6]
    assert hole == pytest.approx(5, abs=1e-4)
    exact = 30 * 30 * 5 - math.pi * 25 * 5
    assert mesh.volume == pytest.approx(exact, rel=1e-3)
    assert mesh.volume > exact, "straight sides across a hole leave it slightly small"


def test_a_3mf_says_what_it_is_and_sits_on_the_plate(tmp_path):
    part = Plate(thickness=5, size=(30, 20), name="clip & <spring>", part_id="P-7", color="#ff8000")
    path = write_3mf(part, tmp_path / "clip.3mf").path
    model = _model(path)
    objects = model.GetMeshObjects()
    assert objects.MoveNext()
    mesh = objects.GetCurrentMeshObject()
    assert mesh.GetName() == "P-7 clip & <spring>"
    assert mesh.GetPartNumber() == "P-7"
    assert mesh.IsManifoldAndOriented()
    items = model.GetBuildItems()
    assert items.MoveNext()
    move = items.GetCurrent().GetObjectTransform().Fields[3]
    assert list(move) == pytest.approx([15, 10, 0])  # the plate is centred, so its corner moves to 0, 0
    text = zipfile.ZipFile(path).read("3D/3dmodel.model").decode()
    assert 'unit="millimeter"' in text
    assert "#FF8000" in text
    assert "6061-T6" in text


# Plate profiles ---------------------------------------------------------------------------------------


def test_a_dxf_is_full_size_with_true_arcs_and_circles(tmp_path):
    done = write_dxf(side_plate(), tmp_path / "side.dxf")
    drawing = readfile(done.path)
    assert drawing.header["$INSUNITS"] == 4  # millimetres
    space = drawing.modelspace()
    [outline] = space.query('LWPOLYLINE[layer=="OUTLINE"]')
    assert outline.closed
    points = np.array(outline.get_points("xyb"))
    assert (points[:, 0].min(), points[:, 0].max()) == pytest.approx((-60, 60))
    assert (points[:, 1].min(), points[:, 1].max()) == pytest.approx((-40, 40))
    # Four quarter circles: the bulge of a 90 degree arc is tan(22.5 deg) = 0.4142, all turning one way.
    bulges = points[:, 2][points[:, 2] != 0]
    assert abs(bulges) == pytest.approx([math.sqrt(2) - 1] * 4)
    assert len(set(np.sign(bulges))) == 1
    [cutout] = space.query('LWPOLYLINE[layer=="CUTOUTS"]')
    corners = sorted((round(x), round(y)) for x, y in cutout.get_points("xy"))
    assert corners == [(-40, -20), (-20, -20), (-20, 10)]

    def holes(layer: str) -> list[tuple[float, float, float]]:
        circles = space.query(f'CIRCLE[layer=="{layer}"]')
        return [(round(c.dxf.center.x, 6), round(c.dxf.center.y, 6), 2 * c.dxf.radius) for c in circles]

    assert holes("HOLES") == [(40, 25, 5), (0, 0, 22)]
    assert holes("HOLES_BLIND") == [(10, 30, 6)]
    assert holes("HOLES_TAPPED") == [(40, -25, 4)]
    notes = " | ".join(t.dxf.text for t in space.query("TEXT"))
    assert "S-1 side plate" in notes
    assert "10-32 tapped through (4 mm drill)" in notes
    assert "2 mm deep from the bottom face" in notes


def test_the_arcs_bulge_outwards_as_the_solid_does(tmp_path):
    # Area by hand: 120 x 80, less the corners' (4 - pi) r^2, less a 20 x 30 triangle.
    path = write_dxf(side_plate(), tmp_path / "side.dxf").path
    from ezdxf.path import make_path

    space = readfile(path).modelspace()

    def area(entity) -> float:
        p = np.array([(v.x, v.y) for v in make_path(entity).flattening(0.0005)])
        return abs(np.dot(p[:-1, 0], p[1:, 1]) - np.dot(p[1:, 0], p[:-1, 1])) / 2

    outline = area(space.query('LWPOLYLINE[layer=="OUTLINE"]')[0])
    assert outline == pytest.approx(120 * 80 - (4 - math.pi) * 100, abs=0.1)
    assert area(space.query('LWPOLYLINE[layer=="CUTOUTS"]')[0]) == pytest.approx(300)


def test_the_other_hand_is_drawn_as_its_mirror_image():
    one, other = flat_profile(side_plate()), flat_profile(Mirrored(base=side_plate()))
    assert [(h.x, -h.y, h.label) for h in one.holes] == [(h.x, h.y, h.label) for h in other.holes]
    assert abs(one.outline.area) == pytest.approx(abs(other.outline.area))
    # The mirrored solid really does have its blind hole at y = -30, below the top face.
    from build123d import Vector

    solid = Mirrored(base=side_plate()).shape()
    assert not solid.is_inside(Vector(10, -30, 1))
    assert solid.is_inside(Vector(10, 30, 1))


def test_a_curve_that_is_not_an_arc_is_followed_closely():
    @dataclass(eq=False, kw_only=True)
    class Oval(Plate):
        def build(self, lod):
            from build123d import Ellipse, extrude

            return extrude(Ellipse(50, 30), self.thickness)

    profile = flat_profile(Oval(thickness=5, size=(100, 60)))
    assert abs(profile.outline.area) == pytest.approx(math.pi * 50 * 30, rel=2e-4)
    assert any("short lines" in n for n in profile.notes)


def test_what_is_not_a_flat_plate_is_refused(tmp_path):
    with pytest.raises(ExportError, match="not one flat plate"):
        write_dxf(RectTube(length=100), tmp_path / "tube.dxf")
    with pytest.raises(ExportError, match="top"):
        write_dxf(Corner(), tmp_path / "corner.dxf")
    assert list(tmp_path.iterdir()) == []


def test_a_hole_through_the_edge_is_pointed_out():
    plate = Plate(thickness=5, size=(50, 50))
    plate.drill("top", 25, 0, hole=Hole(8))
    assert any("overlap" in n for n in flat_profile(plate).notes)
    assert flat_profile(side_plate()).notes == ()


def test_half_a_small_hole_is_noticed_on_a_big_plate():
    big = Plate(thickness=3, size=(600, 400))
    big.drill("top", 300, 0, hole=Hole(3))  # removes only 5 of the 360,000 mm^3
    big.drill("top", 0, 0, hole=Hole(3))
    assert any("overlap" in n for n in flat_profile(big).notes)


L_SHAPE = ((0, 0), (100, 0), (100, 40), (40, 40), (40, 100), (0, 100))
WINDOW = ((10, 10), (30, 10), (30, 30), (10, 30))


@pytest.mark.parametrize("turn", [1, -1])
def test_a_plate_keeps_its_windows_whichever_way_the_points_run(turn):
    plate = Plate(thickness=6, outline=L_SHAPE[::turn], cutouts=(WINDOW[::turn],))
    plate.drill("top", 70, 20, hole=Hole(5))
    profile = flat_profile(plate)
    assert abs(profile.outline.area) == pytest.approx(100 * 40 + 60 * 40)
    assert [abs(c.area) for c in profile.cutouts] == pytest.approx([400])
    assert [(h.x, h.y, h.layer) for h in profile.holes] == [(70, 20, "HOLES")]
    assert profile.notes == ()


def test_rounded_corners_agree_with_the_asked_outline():
    # Five outside corners lose (1 - pi/4) r^2 each, and the inside corner gains it.
    profile = flat_profile(Plate(thickness=6, outline=L_SHAPE, corner_radius=8))
    assert abs(profile.outline.area) == pytest.approx(6400 - 4 * (1 - math.pi / 4) * 64)
    assert profile.notes == ()


def test_a_solid_without_an_asked_window_or_hole_is_not_drawn(tmp_path):
    @dataclass(eq=False, kw_only=True)
    class Forgetful(Plate):
        """Its ``build`` leaves out the windows, or the holes."""

        forgets: str = "windows"

        def build(self, lod):
            from build123d import Box, Pos

            windows = 0 if self.forgets == "windows" else self.cutouts
            body = Pos(0, 0, 3) * Box(100, 100, 6)
            return body - Pos(20, 20, 3) * Box(20, 20, 6) if windows else body

    with pytest.raises(ExportError, match=r"window .*x=10, y=10 is not cut"):
        write_dxf(Forgetful(thickness=6, size=(100, 100), cutouts=(WINDOW,)), tmp_path / "a.dxf")
    plate = Forgetful(thickness=6, size=(100, 100), cutouts=(WINDOW,), forgets="holes")
    assert flat_profile(plate).notes == ()
    plate.drill("top", -20, 5, hole=Hole(5))
    with pytest.raises(ExportError, match=r"hole at x=-20, y=5 .* is missing"):
        write_dxf(plate, tmp_path / "b.dxf")
    assert list(tmp_path.iterdir()) == []


def test_windows_that_run_together_are_pointed_out():
    beside = tuple((x + 10, y) for x, y in WINDOW)
    profile = flat_profile(Plate(thickness=6, size=(100, 100), cutouts=(WINDOW, beside)))
    assert len(profile.cutouts) == 1
    assert any("asks for 2 windows and the drawing has 1" in n for n in profile.notes)
    open_side = ((40, -10), (60, -10), (60, 10), (40, 10))
    notes = flat_profile(Plate(thickness=6, size=(100, 100), cutouts=(open_side,))).notes
    assert any("reach an edge" in n for n in notes)


# Together ---------------------------------------------------------------------------------------------

MAKE_ALL = """
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[2])
from test_export_files import kit
from frccad.export.reports import write_part_files
from frccad.export.step import write_step
write_part_files(kit(), Path(sys.argv[1]))
write_step(kit(), Path(sys.argv[1]) / "all.step")
"""


def kit() -> Assembly:
    a = Assembly("kit")
    a.add(side_plate(), "near", at=Frame.identity())
    a.add(Mirrored(base=side_plate()), "far", at=Frame.at(z=50))
    a.add(Corner(name="corner"), "corner", at=Frame.at(x=200))
    a.add(HexShaft(length=100, name="corner"), "shaft", at=Frame.at(x=300))
    return a


def test_each_made_part_gets_its_files_and_they_never_change(tmp_path):
    first = {e.path.name: e.path.read_bytes() for e in write_part_files(kit(), tmp_path / "a")}
    first["all.step"] = write_step(kit(), tmp_path / "a" / "all.step").path.read_bytes()
    kinds = sorted(name.rsplit(".", 1)[1] for name in first)
    assert kinds == ["3mf", "dxf", "dxf", "step", "step", "step", "step", "step", "stl"]
    # A new process has other memory addresses, counters, hash seeds and clock times, and an empty cache.
    fresh = {**os.environ, "FRCCAD_CACHE": str(tmp_path / "cache"), "PYTHONHASHSEED": "7"}
    command = [sys.executable, "-c", MAKE_ALL, str(tmp_path / "b"), str(Path(__file__).parent)]
    subprocess.run(command, check=True, env=fresh)
    second = {p.name: p.read_bytes() for p in (tmp_path / "b").iterdir()}
    assert second == {p.name: p.read_bytes() for p in (tmp_path / "a").iterdir()}
    assert set(second) == {*first, MANIFEST}


def side(x: float) -> Plate:
    plate = Plate(thickness=3, size=(80, 40), name="side")
    plate.drill("top", x, 0, 5)
    return plate


def design(*parts: Part, name: str = "t") -> Assembly:
    a = Assembly(name)
    for i, part in enumerate(parts):
        a.add(part, f"p{i}", at=Frame.at(y=100 * i))
    return a


def test_an_old_drawing_does_not_stay_beside_the_new_one(tmp_path):
    def names() -> set[str]:
        return {p.name for p in tmp_path.iterdir()} - {MANIFEST}

    (tmp_path / "notes.txt").write_text("written by a student")
    write_part_files(design(Plate(thickness=3, size=(50, 30), name="other"), name="else"), tmp_path)
    kept = {"notes.txt", "other.step", "other.dxf"}
    write_part_files(design(side(0)), tmp_path)
    assert names() == kept | {"side.step", "side.dxf"}
    # Another format of the same part joins the first ones.
    write_part_files(design(side(0)), tmp_path, formats=["step"])
    assert names() == kept | {"side.step", "side.dxf"}
    # The hole moved: the DXF from before must not survive a run that writes only STEP.
    write_part_files(design(side(10)), tmp_path, formats=["step"])
    assert names() == kept | {"side.step"}
    two = {e.path.name for e in write_part_files(design(side(10), side(20)), tmp_path)}
    assert len(two) == 4
    assert names() == kept | two, "the file with the plain name is gone"


def test_one_file_for_two_shop_numbers_names_both(tmp_path):
    rails = [RectTube(length=300, part_id=n, name="tube") for n in ("INT-010", "INT-011")]
    [done] = write_part_files(design(*rails), tmp_path)
    assert done.path.name == "INT-010-INT-011-tube.step"
    # The command line prints the notes of every file together, so each one names its file.
    assert any(n.startswith("INT-010-INT-011-tube.step: INT-010, INT-011 are") for n in done.notes)


def test_the_other_hand_has_a_number_of_its_own_in_every_file(tmp_path):
    pair = design(side_plate(), Mirrored(base=side_plate()))
    names = {e.path.name for e in write_part_files(pair, tmp_path, formats=["step", "dxf"])}
    assert {n.split("-side")[0] for n in names} == {"S-1", "S-1-M"}
    [found] = read_step(tmp_path / "S-1-M-side-plate-mirrored.step")
    assert found.product.startswith("S-1-M ")
    texts = [
        t.dxf.text for t in readfile(tmp_path / "S-1-M-side-plate-mirrored.dxf").modelspace().query("TEXT")
    ]
    assert any("S-1-M" in t for t in texts)
    path = write_3mf(Mirrored(base=side_plate()), tmp_path / "m.3mf").path
    assert "S-1-M" in zipfile.ZipFile(path).read("3D/3dmodel.model").decode()
