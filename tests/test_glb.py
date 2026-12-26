"""The GLB is read back with an independent library and compared with the assembly."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Barrier

import numpy as np
import pytest
import trimesh

from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.export.glb import appearance, scene_data, write_glb
from frccad.parts.stock import HexShaft, Plate, RectTube


def lift() -> Assembly:
    a = Assembly("lift")
    base = a.add(RectTube(length=300), "base", at=Frame.identity())
    one = a.add(RectTube(length=200, height=25.4), "one")
    a.mount(
        one["bottom"].shifted(x=100), base["top"].shifted(x=150), joint=Joint("raise", "prismatic", 0, 400)
    )
    arm = Assembly("arm")
    hub = arm.add(Plate(thickness=10, size=(40, 40)), "hub", at=Frame.identity())
    rod = arm.add(HexShaft(length=250), "rod")
    arm.mount(rod["axis"], hub["top"].turned(20), joint=Joint("spin", "revolute", -30, 100, home=10))
    arm.expose("base", hub["bottom"])
    node = a.add(arm, "arm")
    a.mount(node["base"], one["left"].shifted(x=20))
    a.configure("up", **{"raise": 350, "arm/spin": 90})
    return a


def test_file_opens_elsewhere_with_the_same_volumes_and_places(tmp_path) -> None:
    a = lift()
    scene = trimesh.load(write_glb(a, tmp_path / "a.glb"))
    for p in a.parts():
        transform, name = scene.graph.get(p.path)
        mesh = scene.geometry[name]
        true = p.part.shape()
        assert abs(mesh.volume) == pytest.approx(true.volume, rel=2e-3)
        c = true.center()
        want = np.array(p.frame.point((c.X, c.Y, c.Z))) / 1000
        got = trimesh.transform_points([mesh.center_mass], transform)[0]
        assert got == pytest.approx((want[0], want[2], -want[1]), abs=1e-5)


def test_the_file_stands_in_the_pose_that_was_asked_for(tmp_path) -> None:
    a = lift()
    scene = trimesh.load(write_glb(a, tmp_path / "up.glb", pose="up"))
    for p in a.parts("up"):
        x, y, z = p.frame.origin
        assert scene.graph.get(p.path)[0][:3, 3] == pytest.approx((x / 1000, z / 1000, -y / 1000), abs=1e-6)


def test_two_programs_can_write_one_file_at_the_same_moment(tmp_path, monkeypatch) -> None:
    a, both_have_written, replace = lift(), Barrier(2, timeout=20), Path.replace
    write_glb(a, tmp_path / "first.glb")

    def late(self, target):
        both_have_written.wait()
        return replace(self, target)

    monkeypatch.setattr(Path, "replace", late)
    with ThreadPoolExecutor(2) as pool:
        done = list(pool.map(lambda _: write_glb(a, tmp_path / "a.glb"), range(2)))
    assert done[0].read_bytes() == (tmp_path / "first.glb").read_bytes()
    assert {f.name for f in tmp_path.iterdir()} == {"a.glb", "first.glb"}


def test_identical_parts_are_stored_once(tmp_path) -> None:
    a, one = Assembly("many"), Assembly("one")
    for i in range(200):
        a.add(RectTube(length=300), f"t{i}", at=Frame.at(y=30 * i))
    one.add(RectTube(length=300), "t", at=Frame.identity())
    many_bytes = write_glb(a, tmp_path / "many.glb").stat().st_size
    one_bytes = write_glb(one, tmp_path / "one.glb").stat().st_size
    assert many_bytes < one_bytes + 200 * 2200  # details only, no repeated triangles


def test_joint_data_reproduces_the_named_pose() -> None:
    a = lift()
    data = scene_data(a)
    pose = data["configurations"]["up"]

    def matrix(values):
        return np.vstack([np.array(values).reshape(3, 4), (0, 0, 0, 1)])

    for entry, real in zip(data["parts"], a.parts("up"), strict=True):
        m = np.eye(4)
        for path in entry["moves_with"]:
            j = data["joints"][path]
            q, frame = np.radians(pose[path]), matrix(j["frame"])
            move = np.eye(4)
            if j["kind"] == "revolute":
                move[:2, :2] = [[np.cos(q), -np.sin(q)], [np.sin(q), np.cos(q)]]
            else:
                move[2, 3] = pose[path]
            m = m @ frame @ move @ np.linalg.inv(frame)
        assert np.allclose(m @ matrix(entry["frame"]), real.frame.matrix, atol=1e-4)


def test_a_mirrored_part_keeps_its_material_and_gets_its_own_number() -> None:
    plate = Plate(thickness=6, size=(40, 30), material="polycarbonate", part_id="A-1")
    a = Assembly("pair")
    a.add(plate, "one", at=Frame.identity())
    a.add(Mirrored(base=plate), "other", at=Frame.at(z=50))
    one, other = scene_data(a)["parts"]
    assert (one["part_id"], other["part_id"]) == ("A-1", "A-1-M")
    assert one["material"] == other["material"] == "polycarbonate"
    left, right = (appearance(p) for p in a.parts())
    assert left == right
