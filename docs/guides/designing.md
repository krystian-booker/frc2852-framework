# Designing for this team

What works with saws, drills, a lathe and 3D printers, and with REV motors. The numbers come from
`docs/research/07-frc-design-practice.md`, which names the team or maker behind each one. Treat them as good
starting points. The team's own measurements win.

## Before you draw

1. Write down what the mechanism must do: which game piece, from where to where, how fast, how many per second.
2. Find the game piece's real size, squash and grip. If nobody has measured it, say so.
3. Choose the simplest mechanism that does it. One roller that works beats three that need tuning.
4. Decide how it comes off the robot. Aim for 8 screws or fewer, and no cut wires.

## Making parts by hand

A student with a scribe and a drill press places a hole within about 0.8 mm. A printed drill guide gets about
0.3 mm. A #9 hole for a #10 screw forgives 0.15 mm, and half of that where the screw goes into bought threads.
There `fasten` drills 7/32 in, which forgives 0.37 mm. So:

- **Let one part place the others.** Drill the second part through the first, or bolt both and drill them together.
- **Use bought hole patterns.** Gussets, bearing blocks and gearbox faces are already accurate.
- **Keep gearboxes and tube plugs near a square corner of a plate**, or within about 9 in of one of its two square
  edges. A guide that is pushed against the edges puts them within 0.3 mm, or 0.7 mm where it has to move along.
  Further in, the whole group can be 0.8 to 1.4 mm off.
- **Make every belt and chain fit.** Even two holes from one guide can be 0.6 mm from their distance. No belt allows that,
  so give each one an idler, and keep its shafts within about 7.5 in. A chain does, if one guide drills both holes: that
  is about 7.5 in too. Otherwise put a third shaft between them, or give it a cam or a turnbuckle. See
  [mechanisms.md](mechanisms.md#make-every-belt-and-chain-fit).
- **Two bearings per shaft.** A third one fights the other two when holes are hand-drilled.
- **Straight saw cuts are cheap.** Curves in plate are cut by hand from a paper template, so keep them few and gentle.
- **Print what is complicated**: bearing blocks for light loads, spacers, pulleys, sensor mounts, drill guides. Do not
  print what a robot hits the wall with.

## Choosing material

| Part | Use | Why |
|---|---|---|
| Frame | 1x2 tube, 1/8 in wall, 6061-T6 | Holds threads and rivets, and survives hits |
| Side plates of rollers | 1/4 in polycarbonate | Bends in a crash and comes back |
| Small brackets | 1/8 in aluminum or bought gussets | Large aluminum plates are hard to make well here |
| Shafts | 1/2 in hex. 7075 where a chain or arm pulls on it | 6061 twists at about half the torque |
| Arms | Tube on a dead axle, sprocket bolted to the arm | No key or hex has to carry the arm's torque |

**Never put threadlocker near polycarbonate**: it cracks. Use locknuts. Put a sleeve or crush block inside a tube
wherever a bolt squeezes it.

## Speed, torque and motors

- Plan a motor at its **current limit**, not at stall. A NEO on 40 A gives about 1 N-m.
- Put the ratio near the load. An arm wants its last step, usually #35 or #25 chain, at the pivot itself.
- A MAXPlanetary's output shaft must not carry an arm. The arm turns on its own axle.
- A roller that picks up from the floor should run at about twice the robot's driving speed at its surface.
- An arm needs 30:1 to 200:1. Check the time it takes, and check what it does when it hits something.
- Gears: add 0.003 in to the exact distance. Belts: exact. Chain, with holes that are drilled by hand: 0.02 in less than
  exact, as the generators do. More than 0.018 in too far apart is too tight for #25, and 0.012 in for #35.

`frccad.select` and the generators do these sums. Give them the load and read their notes. The load that you type is a
guess until the parts are drawn, so declare what the mechanism carries (`docs/guides/validation.md`) and let
`power.motor-strength` weigh the finished design. Heavier than planned is the usual result.

**The current limit is part of the design.** The generators lower it when a jam would break the chain or the gearbox.
The report lists every limit in one line; give that line to whoever writes the robot code.

## Every moving thing needs

- **A hard stop at both ends of its travel**, on the frame, and strong enough for the arm at full speed. Put the word
  "stop" in its name. An arm that stops against its own claw bends the claw.
- **A sensor that knows where it is** when the robot turns on.
- **Wires that can follow**, with slack at the pivot and no connector inside the part that bends.
- **Room.** Things made by hand are out by 1 to 2 mm, so leave 3 mm or more between parts that pass each other. Leave
  5 mm (0.2 in) under a limit on height or reach.

## The game piece

The checks look at robot parts. They do not know what the mechanism is for. In one of our demonstrations, a clean
report hid a roller that only skimmed the ball and a guide that blocked it. So put the piece in the model with
`frccad.rules.field.game_piece(2026, "FUEL")`, place it along its whole path, and measure what it touches with
`frccad.checks.interference.find_overlaps`. `tests/test_designs.py` shows how for the intake.

To see what a game piece touches on its way through a mechanism, use `frccad.rules.carry`: see
[A game piece of any shape](season-updates.md#a-game-piece-of-any-shape).

## Weight and balance

Keep the battery and the drive low. Fill in every mass, because a total with gaps is too low, and the report names
the gaps. Check tipping with the mechanism up, at full braking.
