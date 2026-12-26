"""A printed tray that does not fit the printer: it reaches over crossmembers that are 11-1/2 in apart."""

from designs import demo_structure
from frccad.design import Design
from frccad.generators.electronics import Spot, electronics_tray, fasten_devices
from frccad.generators.fastening import fasten
from frccad.parts.electrical import device
from frccad.units import inch

GOOD, BAD = inch(16), inch(24)  # length of the frame, which sets how far apart its crossmembers are


def design(fault: bool = True) -> Design:
    """The tube frame of demonstration A, with a tray screwed to its middle and front crossmembers."""
    length = BAD if fault else GOOD
    frame = demo_structure.design(length=length, width=inch(26))  # so its crossmembers are 24 in long
    tubes = [frame.nodes["middle_cross"], frame.nodes["front_cross"]]
    apart = length / 2 - inch(0.5)
    tray = electronics_tray(
        {"power": Spot(device("rev.mini-power-module"), 0, 0)}, size=(apart + inch(0.9), 140),
        screws=[(x, y) for x in (-apart / 2, apart / 2) for y in (-60, 60)],
    )  # fmt: skip
    fasten_devices(tray)
    node = frame.add(tray, "tray")
    middle = tubes[0]["top"].shifted(x=inch(12) + 160)
    frame.mount(node["mount"], middle.turned(90).shifted(x=-apart / 2))
    fasten(frame, node["mount"], tubes, crush="sleeve", only_here=True)
    return Design(frame)
