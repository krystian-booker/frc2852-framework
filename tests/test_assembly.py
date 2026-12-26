"""Assembly behaviour, checked against positions worked out by hand."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pytest

from frccad.core import geometry
from frccad.core.assembly import Assembly, AssemblyError, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft, check_fit
from frccad.core.part import LOD, Mirrored, Part


@dataclass(eq=False, kw_only=True)
class Block(Part):
    """A box resting on z=0, centred in x and y."""

    size: tuple[float, float, float] = (100.0, 50.0, 10.0)

    def interfaces(self):
        x, y, z = self.size
        return {
            "top": Interface("top", Frame.looking((0, 0, z), "+Z"), Face(x, y)),
            "bottom": Interface("bottom", Frame.looking((0, 0, 0), "-Z"), Face(x, y)),
            "side": Interface("side", Frame.looking((0, y / 2, z / 2), "+Y"), Face(x, z)),
            "holes": Interface(
                "holes", Frame.looking((0, 0, z), "+Z"), HolePattern(((10, 5), (-10, 5)), Hole(5))
            ),
        }

    def build(self, lod):
        from build123d import Box, Pos

        x, y, z = self.size
        return Pos(0, 0, z / 2) * Box(x, y, z)


@dataclass(eq=False, kw_only=True)
class Rod(Part):
    length: float = 200.0
    diameter: float = 10.0

    def interfaces(self):
        return {"axis": Interface("axis", Frame.identity(), Shaft(Profile.ROUND, self.diameter, self.length))}

    def build(self, lod):
        from build123d import Cylinder, Pos

        return Pos(0, 0, self.length / 2) * Cylinder(self.diameter / 2, self.length)


@dataclass(eq=False, kw_only=True)
class Ring(Part):
    bore: float = 10.0
    width: float = 8.0

    def interfaces(self):
        return {"bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, self.bore, self.width))}

    def build(self, lod):
        from build123d import Cylinder, Pos

        return Pos(0, 0, self.width / 2) * (
            Cylinder(self.bore, self.width) - Cylinder(self.bore / 2, self.width)
        )


def test_mount_puts_faces_together() -> None:
    a = Assembly("stack")
    base = a.add(Block(), "base", at=Frame.identity())
    lid = a.add(Block(size=(20, 20, 5)), "lid")
    a.mount(lid["bottom"], base["top"].shifted(x=30), gap=1)
    frame = {p.path: p.frame for p in a.parts()}["lid"]
    assert frame.origin == pytest.approx((30, 0, 11))
    assert frame.z_axis == pytest.approx((0, 0, 1))


def test_items_on_a_shaft_are_placed_by_distance() -> None:
    a = Assembly("shaft")
    rod = a.add(Rod(), "rod", at=Frame.looking((0, 0, 50), "+Y"))
    near, far = a.add(Ring(), "near"), a.add(Ring(), "far")
    a.on_shaft(near["bore"], rod["axis"], at=20)
    join = a.on_shaft(far["bore"], rod["axis"], at=150, flip=True)
    frames = {p.path: p.frame for p in a.parts()}
    assert frames["near"].origin == pytest.approx((0, 20, 50))
    assert frames["far"].origin == pytest.approx((0, 150, 50))
    assert frames["far"].z_axis == pytest.approx((0, -1, 0))
    assert a.axial_overlap(join) == pytest.approx(8)


def test_overlap_shrinks_when_a_ring_hangs_off_the_end() -> None:
    a = Assembly("shaft")
    rod = a.add(Rod(length=100), "rod", at=Frame.identity())
    ring = a.add(Ring(width=8), "ring")
    assert a.axial_overlap(a.on_shaft(ring["bore"], rod["axis"], at=97)) == pytest.approx(3)


def test_second_join_is_a_claim_that_reports_its_error() -> None:
    a = Assembly("two bearings")
    left = a.add(Ring(), "left", at=Frame.looking((0, 0, 0), "+Y"))
    right = a.add(Ring(), "right", at=Frame.looking((0.3, 150, 0.4), "+Y"))
    rod = a.add(Rod(), "rod")
    first = a.on_shaft(rod["axis"], left["bore"], at=-10)
    second = a.on_shaft(rod["axis"], right["bore"])
    assert first.places
    assert not second.places
    assert a.claim_error(first) == pytest.approx((0, 0), abs=1e-9)
    assert a.claim_error(second) == pytest.approx((0.5, 0), abs=1e-6)


def test_face_claim_notices_a_part_facing_the_wrong_way() -> None:
    a = Assembly("wrong way")
    base = a.add(Block(), "base", at=Frame.identity())
    lid = a.add(Block(), "lid", at=Frame.at(z=10))
    assert a.claim_error(a.mount(lid["top"], base["top"]))[1] == pytest.approx(180)
    assert a.claim_error(a.mount(lid["bottom"], base["top"])) == pytest.approx((0, 0), abs=1e-6)


def arm() -> Assembly:
    a = Assembly("arm")
    pin = a.add(Ring(), "pin", at=Frame.looking((0, 0, 100), "+Y"))
    link = a.add(Rod(length=300), "link")
    a.mount(link["axis"], pin["bore"], joint=Joint("pivot", "revolute", 0, 120))
    tip = a.add(Block(size=(10, 10, 10)), "tip")
    a.mount(tip["side"], link["axis"].shifted(x=50))
    a.expose("tip", tip["top"])
    a.configure("stowed", pivot=0)
    a.configure("deployed", pivot=90)
    return a


def test_joint_moves_everything_beyond_it() -> None:
    a = arm()
    stowed = {p.path: p for p in a.parts("stowed")}
    deployed = {p.path: p for p in a.parts("deployed")}
    assert stowed["pin"].frame.is_close(deployed["pin"].frame)
    assert stowed["pin"].moves_with == ()
    assert deployed["tip"].moves_with == ("pivot",)
    d = [b - c for b, c in zip(stowed["tip"].frame.origin, stowed["pin"].frame.origin, strict=True)]
    e = [b - c for b, c in zip(deployed["tip"].frame.origin, deployed["pin"].frame.origin, strict=True)]
    assert d[1] == pytest.approx(e[1])  # turning about Y leaves Y alone
    assert d[0] * e[0] + d[2] * e[2] == pytest.approx(0, abs=1e-6)  # and swings the rest through 90 degrees


def test_a_part_mounted_on_a_moving_subassembly_moves_with_it() -> None:
    robot = Assembly("robot")
    node = robot.add(arm(), "arm", at=Frame.at(x=500))
    camera = robot.add(Block(size=(5, 5, 5)), "camera")
    robot.mount(camera["bottom"], node["tip"])
    parts = {p.path: p for p in robot.parts({"arm/pivot": 45})}
    assert parts["camera"].moves_with == ("arm/pivot",) == parts["arm/tip"].moves_with
    home = {p.path: p for p in robot.parts()}
    relative = home["arm/tip"].frame.inverse() @ home["camera"].frame
    assert (parts["arm/tip"].frame.inverse() @ parts["camera"].frame).is_close(relative)
    assert not parts["camera"].frame.is_close(home["camera"].frame)


def test_following_joint_uses_its_ratio() -> None:
    a = Assembly("cascade")
    base = a.add(Block(), "base", at=Frame.identity())
    one, two = a.add(Block(), "one"), a.add(Block(), "two")
    a.mount(one["bottom"], base["top"], joint=Joint("stage1", "prismatic", 0, 600))
    a.mount(two["bottom"], one["top"], joint=Joint("stage2", "prismatic", 0, 600, follows="stage1"))
    assert {p.path: p for p in a.parts({"stage1": 100})}["two"].frame.origin[2] == pytest.approx(220)
    with pytest.raises(AssemblyError, match="follows"):
        a.pose({"stage2": 5})


def lift() -> Assembly:
    a = Assembly("lift")
    base, top = a.add(Block(), "base", at=Frame.identity()), a.add(Block(), "top")
    a.mount(top["bottom"], base["top"], joint=Joint("raise", "prismatic", 0, 600, home=50))
    a.configure("up", **{"raise": 600})
    return a


def test_home_is_a_pose_like_any_other() -> None:
    a = lift()
    assert a.pose("home") == a.pose() == {"raise": 50}
    assert a.parts("home")[1].frame.is_close(a.parts()[1].frame)
    with pytest.raises(KeyError, match="known: home, up"):
        a.pose("down")


def test_a_pose_beyond_the_limits_is_said() -> None:
    a = lift()
    assert a.beyond_limits() == a.beyond_limits("up") == a.beyond_limits({"raise": 0}) == []
    assert a.beyond_limits({"raise": 980}) == ["raise is at 980 mm, but its limits are 0 to 600 mm"]
    assert a.beyond_limits({"raise": -1}) == ["raise is at -1 mm, but its limits are 0 to 600 mm"]


@pytest.mark.parametrize(
    "limits", [(-float("inf"), float("inf"), 0), (0, float("inf"), 0), (0, 90, float("nan"))]
)
def test_a_joint_needs_finite_limits_and_says_what_to_write(limits) -> None:
    lower, upper, home = limits
    with pytest.raises(AssemblyError, match=r"joint spin: give finite limits.* write 0, 360"):
        Joint("spin", "revolute", lower, upper, home=home)


def test_mistakes_give_useful_errors() -> None:
    a = Assembly("mistakes")
    base = a.add(Block(), "base", at=Frame.identity())
    loose = a.add(Block(), "loose")
    with pytest.raises(AssemblyError, match="loose is not placed"):
        a.parts()
    with pytest.raises(KeyError, match="it has: bottom, holes, side, top"):
        base["lid"]
    with pytest.raises(AssemblyError, match="use mount"):
        a.on_shaft(loose["bottom"], base["top"])
    third = a.add(Block(), "third")
    a.mount(third["bottom"], loose["top"])
    with pytest.raises(AssemblyError, match="depends on itself"):
        a.mount(loose["bottom"], third["top"])
    with pytest.raises(KeyError, match="no joint named elbow"):
        a.pose({"elbow": 5})


def test_fit_rules() -> None:
    def shaft(profile, size):
        return Interface("s", Frame.identity(), Shaft(profile, size, 100))

    def bore(profile, size, drives=False):
        return Interface("b", Frame.identity(), Bore(profile, size, 10, drives))

    half = 12.7
    assert check_fit(shaft(Profile.HEX, half), bore(Profile.HEX, half)).ok
    assert check_fit(bore(Profile.HEX, half), shaft(Profile.HEX, half)).ok
    assert not check_fit(shaft(Profile.HEX, half), bore(Profile.HEX, 9.525)).ok
    assert not check_fit(shaft(Profile.HEX, half), bore(Profile.ROUND, 13.75)).ok  # corners are 14.66 mm
    assert check_fit(shaft(Profile.HEX, half), bore(Profile.ROUND, 15)).ok
    assert not check_fit(shaft(Profile.HEX, half), bore(Profile.ROUND, 15, drives=True)).ok
    face = Interface("f", Frame.identity(), Face())
    assert not check_fit(shaft(Profile.ROUND, 10), face).ok


def test_hole_patterns_must_line_up_face_to_face() -> None:
    def pattern(*points):
        return Interface("p", Frame.identity(), HolePattern(points, Hole(5)))

    assert check_fit(pattern((10, 5), (-10, 5)), pattern((10, -5), (-10, -5))).ok
    assert not check_fit(pattern((10, 5), (-10, 5)), pattern((10, 5), (-10, 5))).ok
    assert not check_fit(pattern((10, 5)), pattern((10, -5), (0, 0))).ok


def test_equal_parameters_share_geometry_and_disk_cache(tmp_path, monkeypatch, saved_long_ago) -> None:
    monkeypatch.setenv("FRCCAD_CACHE", str(tmp_path))
    geometry.forget()
    first, twin, other = Block(name="a"), Block(name="b"), Block(size=(100, 50, 11))
    assert first.key == twin.key != other.key
    assert first.shape() is twin.shape()
    other.shape()
    assert geometry.stats["built"] == 2
    geometry.forget()
    assert twin.shape().volume == pytest.approx(50_000)
    assert geometry.stats == {"built": 0, "disk": 1, "memory": 0}
    assert twin.shape(LOD.ENVELOPE).volume == pytest.approx(50_000)
    mesh = geometry.mesh(twin)
    geometry.forget()
    assert (geometry.mesh(twin).vertices == mesh.vertices).all()


def test_a_damaged_cache_file_is_rebuilt(tmp_path, monkeypatch, saved_long_ago) -> None:
    """The kernel can read a file with one wrong bit as a wrong shape, or stop the whole program."""
    monkeypatch.setenv("FRCCAD_CACHE", str(tmp_path))

    def look() -> tuple[float, int, int]:
        geometry.forget()
        mesh = geometry.mesh(Block())
        volume, built = Block().shape().volume, geometry.stats["built"]
        geometry.forget()
        return round(volume, 3), len(mesh.faces), built

    assert look() == (50_000, 12, 1)
    assert look() == (50_000, 12, 0)
    for kind, rebuilt in (("brep/*.bin", 1), ("mesh/*.npz", 0)):
        [file] = tmp_path.glob(kind)
        good = file.read_bytes()
        damaged = [b"", b"garbage", good[:20], good[: len(good) // 2], good + b"0"]
        for at in range(0, len(good), len(good) // 40):
            damaged.append(good[:at] + bytes([good[at] ^ 4]) + good[at + 1 :])
        for data in damaged:
            file.write_bytes(data)
            assert look() == (50_000, 12, rebuilt)
            assert file.read_bytes()[:32] == good[:32], "the damaged file is still there"


def test_a_cache_that_cannot_be_written_only_costs_time(tmp_path, monkeypatch, saved_long_ago) -> None:
    (tmp_path / "file").write_text("")
    monkeypatch.setenv("FRCCAD_CACHE", str(tmp_path / "file"))
    geometry.forget()
    assert geometry.mesh(Block()).faces.shape == (12, 3)
    geometry.forget()


def test_mirrored_part_keeps_interfaces_on_the_geometry() -> None:
    m = Mirrored(base=Block())
    assert m.interface("side").frame.origin == pytest.approx((0, -25, 5))
    assert m.interface("side").frame.z_axis == pytest.approx((0, -1, 0))
    original = Block().interface("holes")
    world = {tuple(round(v, 6) for v in original.frame.point((x, y, 0))) for x, y in original.spec.points}
    mirrored = m.interface("holes")
    got = {tuple(round(v, 6) for v in mirrored.frame.point((x, y, 0))) for x, y in mirrored.spec.points}
    assert got == {(x, -y + 0.0, z) for x, y, z in world}
    assert m.shape().volume == pytest.approx(50_000)


def test_a_pose_can_be_given_back_even_with_following_joints() -> None:
    a = Assembly("lift")
    base, one, two = (a.add(Block(name=n), n) for n in ("base", "one", "two"))
    a.mount(one["bottom"], base["top"], joint=Joint("stage1", "prismatic", 0, 600))
    a.mount(two["bottom"], one["top"], joint=Joint("stage2", "prismatic", 0, 600, follows="stage1"))
    pose = a.pose({"stage1": 100})
    assert a.pose(pose) == pose
    with pytest.raises(AssemblyError, match="follows"):
        a.pose({**pose, "stage2": 50.0})


def test_round_parts_are_meshed_as_finely_as_asked() -> None:
    """The tolerance used to be a share of the edge length, so big circles came out coarse."""
    drum = Rod(diameter=200.0, length=50.0)
    for tolerance in (0.1, 0.01):
        m = geometry.mesh(drum, tolerance=tolerance, angle_deg=60)
        corners = m.vertices[m.faces]
        side = corners[np.ptp(corners[..., 2], axis=1) > 1]  # the round side, not the flat ends
        middles = (side + side[:, [1, 2, 0]]) / 2
        r = np.hypot(middles[..., 0], middles[..., 1])
        assert 100 - r.min() <= tolerance * 1.05


def test_rounded_hex_is_judged_by_its_real_corners() -> None:
    bore = Interface("bore", Frame.identity(), Bore(Profile.ROUND, 13.8, 10))
    sharp = Interface("axis", Frame.identity(), Shaft(Profile.HEX, 12.7, 100))
    turned = Interface("axis", Frame.identity(), Shaft(Profile.ROUNDED_HEX, 12.7, 100, corner=13.75))
    assert not check_fit(sharp, bore).ok  # corners are 14.66 mm across
    fit = check_fit(turned, bore)
    assert fit.ok
    assert fit.clearance == pytest.approx(0.05)


def test_notes_of_every_level_are_collected_once_and_say_where_they_come_from() -> None:
    robot = Assembly("robot")
    robot.notes += ["measure the frame", "drill by hand"]
    for side in ("left", "right"):
        wrist = Assembly("wrist")
        wrist.add(Block(), "block")
        wrist.notes.append("grease the bearing")
        arm = Assembly("arm")
        arm.add(wrist, "wrist")
        arm.notes.append("drill by hand")
        robot.add(arm, side)
    assert [str(n) for n in robot.all_notes()] == [
        "measure the frame",
        "drill by hand",  # said by the robot itself, so it needs no place
        "left/wrist, right/wrist: grease the bearing",
    ]
    assert robot.all_notes()[1].said_by == ("", "left", "right")
    assert robot.notes == ["measure the frame", "drill by hand"]
