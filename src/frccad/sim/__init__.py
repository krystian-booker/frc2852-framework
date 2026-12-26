"""Simulation models made from a design. See ``docs/guides/simulation.md``.

* :mod:`frccad.sim.shapes` - a part as boxes, cylinders, balls and convex pieces.
* :mod:`frccad.sim.mechanism` - the neutral model: links, joints and motors.
* :mod:`frccad.sim.scene` - a mechanism with game pieces, and how they grip and squash.
* :mod:`frccad.sim.mjcf` - the scene as a MuJoCo file.
* :mod:`frccad.sim.run` - runs it. This one needs the extra: ``uv sync --extra sim``.
* :mod:`frccad.sim.lane` - the first example: rollers push balls along a wall.
* :mod:`frccad.sim.advantagescope` - the robot as an AdvantageScope model.
"""
