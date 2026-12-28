# Validation coverage

<!-- Written by `uv run frc-cad docs`. Do not edit; change the code or the catalog. -->

107 checks: 52 exact, 27 mesh, 24 calculation, 4 heuristic. `docs/guides/validation.md` explains how to read a report, and lists what no check covers.

- **exact**: compares numbers or exact shapes.
- **mesh**: measures finely faceted shapes, good to about 0.05 mm.
- **calculation**: a published formula with stated inputs.
- **heuristic**: a rule of thumb. It can be wrong in both directions.

## contract

### `contract.agreement`

The contracts do not contradict each other. *Exact.*

- Does not see: runs only when a contract is given
- Does not see: budgets are compared as given, with no reserve added

### `contract.subsystems`

Each subsystem keeps its contract. *Mesh.*

- Takes for granted: CAN ids are needed only by motor controllers
- Takes for granted: current is the sum of motor current limits
- Takes for granted: a hub may sit anywhere along an agreed shaft, as long as all of it is on the shaft
- Does not see: runs only when a contract is given
- Does not see: between two poses, space is checked in steps of 3 degrees or 15 mm, with all joints moving together. Joints that move one after another go another way
- Does not see: CAN devices other than motor controllers are not counted
- Does not see: does not check that a design reads the shared numbers

## electrical

### `electrical.battery-removal`

The battery comes straight out. *Mesh.*

- Takes for granted: parts tagged 'removable', such as the strap, come off first
- Takes for granted: one named pose with a clear path is enough, because an arm can be moved away
- Does not see: only a straight pull is tried
- Does not see: the cables and the hands that lift it are not modelled

### `electrical.beams`

Nothing blocks a sensor's view. *Mesh.*

- Takes for granted: game pieces are REFERENCE parts, and a sensor is meant to see them
- Does not see: the view is a box round the real cone, so a part near the sensor's edge can be reported wrongly
- Does not see: only named poses are checked, not the travel between them
- Does not see: sunlight, reflections and clear polycarbonate are not considered

### `electrical.bend-radius`

Declared wires bend gently enough. *Calculation.*

- Takes for granted: the smallest bend is the catalog's: 6 x the outside diameter, a maker's typical figure
- Does not see: only wires added as parts.electrical.Wire are seen
- Does not see: wires on moving joints need more than this

### `electrical.channels`

The power hub has a channel for every circuit. *Exact.*

- Takes for granted: each motor controller uses one high-current channel
- Does not see: without declared circuits it counts motor controllers only, not the radio, sensors or controller
- Does not see: it does not check total current or battery voltage

### `electrical.motor-controller`

Every motor has a controller that can drive it. *Exact.*

- Takes for granted: one controller drives one motor, as REV's controllers do
- Does not see: without declared circuits it proves that a pairing exists, not that the wires follow it
- Does not see: it does not compare current limits

### `electrical.motor-count`

No more motors than the season allows. *Exact.*

- Does not see: counts catalog motors only, not servos, fans or other small actuators

### `electrical.ports`

Nothing blocks a connector. *Mesh.*

- Takes for granted: a column as wide as the connector and as deep as its plug and bend stands for each connector, and one 8 mm square for a single wire
- Does not see: connectors are drawn at the middle of a side when the maker does not publish their position
- Does not see: a plug wider than its socket is not seen
- Does not see: it does not prove that a hand or a screwdriver can reach them
- Does not see: only the home pose is checked

### `electrical.swerve-build`

Each swerve module is a build that SDS documents. *Exact.*

- Does not see: it cannot see how a real module was built: measure every Vortex screw with the depth gauge

### `electrical.wire-sizes`

The wires that are drawn are as thick as their circuits and the season say. *Exact.*

- Does not see: rules.power judges the wire of each circuit by its breaker; this only looks whether it can
- Does not see: wires that are not drawn between battery, breaker and hub are not judged at all
- Does not see: a wire between two devices that only use power is taken for a signal wire

## fastening

### `fastening.access`

Screws go in, and a tool reaches them. *Mesh.*

- Takes for granted: a straight driver needs 100 mm above the head; a hex key needs 60 degrees of swing
- Does not see: looks at the finished assembly in its home pose
- Does not see: treats the head as a plain cylinder
- Does not see: a screw that is covered, or that no tool reaches, is only a note when the design comes apart in straight lines. That shows an order in which it can be built, not that the order is easy
- Does not see: does not model hands

### `fastening.crush`

Bolts do not squeeze hollow tube, or parts that do not meet. *Mesh.*

- Takes for granted: a 1/16 in wall needs support inside; a 1/8 in wall should have it (FRC practice)
- Does not see: does not calculate the clamp force that a wall can take

### `fastening.edge-distance`

Holes keep their distance from edges and from each other. *Mesh.*

- Takes for granted: 1.5 diameters is the least and 2 normal from hole to edge (NASA RP-1228); 2.5 for plastic
- Takes for granted: screws keep 2.5 of their own diameters between their middles, whatever the size of their holes (Aluminum Design Manual 2015, J.5.2). Rivets and other holes count with the size of the hole
- Does not see: judges parts the team makes, not bought ones
- Does not see: ignores the direction of the load
- Does not see: compares only holes that are drilled from the same face

### `fastening.engagement`

Screws reach their thread and are not too long. *Exact.*

- Takes for granted: five threads hold a screw in metal, four for light loads
- Takes for granted: nuts match their screws
- Does not see: measures the full thread only; the chamfer at the tip of a real screw is not subtracted
- Does not see: does not know the load, so enough thread is not the same as strong enough

### `fastening.held`

Every part is held by something other than contact. *Mesh.*

- Takes for granted: a screw, rivet, thread, press fit, bearing in its hole, or hub on a shaft holds what it joins
- Takes for granted: the screws of its own kit hold a gearbox, a Vortex or a swerve module together. They are not drawn
- Takes for granted: what a tag such as 'retained: two cable ties' says is true, of that part and what it was put on. The report lists them
- Does not see: one screw is enough, except for a motor or gearbox: it does not judge whether any other part can turn on it, or how strong it is
- Does not see: sliding along a shaft is judged by power.retention, and a screw without a thread by fastening.engagement
- Does not see: does not look at wires, screws, nuts and washers
- Does not see: misses a gearbox without screws when its output is fixed to something that is held

### `fastening.holes`

Every fastener has a hole, and every fastener hole has a fastener. *Mesh.*

- Takes for granted: a hole is for a fastener when it is threaded or names one in for_fastener
- Does not see: spare holes of bought parts are not reported
- Does not see: looks at the home pose only
- Does not see: a screw that cuts into a part which it does not hold is found by geometry.interference

### `fastening.nut-access`

Nuts go on, and a socket fits round them. *Mesh.*

- Takes for granted: any socket fits in a circle twice the wrench size
- Does not see: no source gives the outside size of sockets, so tight places need the team's own measurement in options['socket_od_mm']
- Does not see: an open-ended wrench is not considered

### `fastening.rivets`

Rivets suit their stack and their holes. *Exact.*

- Does not see: the makers give no size for the formed end, so the room behind the stack is only drawn

### `fastening.threadlocker`

Screws are locked, and threadlocker stays away from polycarbonate. *Heuristic.*

- Takes for granted: a nylon locknut locks itself
- Takes for granted: a screw in a metal thread needs threadlocker
- Does not see: only sees polycarbonate that the screw goes through in a hole of about its own size, not parts that threadlocker may drip on

### `fastening.threads`

Threads follow the team standard, or say why not. *Exact.*

- Does not see: reads the reason but cannot judge it

## fixture

### `fixture.accuracy`

The errors that add up stay within what the holes need. *Calculation.*

- Takes for granted: Placement accuracy of one setup is the team profile's 'printed_guide' value.
- Takes for granted: Errors that build up from step to step are added, not averaged (worst case).
- Does not see: Only holes that name their screw say what they need.
- Does not see: The profile's accuracy values are assumptions until the team measures a first part.

### `fixture.clamps`

There is room to clamp the guide, and it survives clamping. *Calculation.*

- Takes for granted: A clamp screw turned hard by hand pushes about 300 N (estimate).
- Takes for granted: Strength across print layers is a quarter of the datasheet value.
- Does not see: Assumes a solid print. Thin walls and low infill are weaker.
- Does not see: Clamps are taken to reach as far as 'clamp_reach_mm' in the team profile says.
- Does not see: Does not check that the frame of a clamp stays clear of the drill chuck.

### `fixture.drill-path`

The drill goes through guide and work without touching plastic. *Exact.*

- Does not see: The drill chuck and the press head are not checked.

### `fixture.drill-reach`

A normal drill reaches through the guide and the work. *Calculation.*

- Takes for granted: Jobber length drills with 25 mm of shank in the chuck.
- Does not see: Assumes the drill stops 2 mm past the far surface.

### `fixture.fit`

The guide goes on the work and touches only where it should. *Exact.*

- Takes for granted: Tube size varies as the Aluminum Association tables allow for 1 x 2 in tube.
- Does not see: The work is drawn at its nominal size; bigger work is checked by arithmetic.
- Does not see: Twist and bend of the stock are not included.

### `fixture.holes`

Every bushing points at its hole. *Exact.*

- Does not see: Compares the CAD solids. A warped or badly scaled print is not seen.

### `fixture.marks`

Punch templates and miter guides mark the right places. *Exact.*

- Does not see: Compares the CAD solids, not how well the mark is made by hand.

### `fixture.pins`

The pin of a moved guide fits the hole it goes through. *Exact.*

- Does not see: A pilot opened to its full size too early leaves the pin loose. The job card says when.

### `fixture.pocket-walls`

There is enough plastic round every bushing. *Mesh.*

- Does not see: Looks at the bushing's length, not at the slope below it.

### `fixture.printer`

The guide fits a printer the way it must be printed. *Exact.*

- Does not see: Does not add a brim.

### `fixture.removal`

The guide can be put on and taken off. *Mesh.*

- Takes for granted: Pins and clamps are out.
- Does not see: Tests a few positions along a straight path.

### `fixture.revision`

Guides belong to this version of the part. *Exact.*

- Does not see: Compares the guide file, not the plastic in your hand. Read the code engraved on it.

### `fixture.seating`

The guide touches its datum face, datum wall and end stop. *Mesh.*

- Does not see: Whether it stays there depends on the clamps.

## geometry

### `geometry.duplicates`

No part was added twice in one place. *Mesh.*

- Does not see: finds only copies of the same part; two different parts in one place are an interference

### `geometry.interference`

Parts do not share space, at any named pose. *Exact.*

- Takes for granted: an overlap thinner than about 0.02 mm is contact, not a collision
- Takes for granted: overlaps declared on a join (press, thread, mesh, compress) are intended while they stay shallow
- Does not see: looks only at home and the named poses; the motion checks look between them
- Does not see: simplified parts can hide a clash with detail that they leave out
- Does not see: where the exact solids give no answer, an overlap under 0.1 mm deep counts as contact
- Does not see: where one part also fits in the other, a clash under 0.15 mm thick is missed
- Does not see: clashes with reference parts, such as game pieces, are listed but not judged
- Does not see: a belt or chain that cuts through its own wheel is judged by power.belt-path, not here

### `geometry.solids`

Every part has a sound solid. *Mesh.*

- Takes for granted: a part the team makes is one piece
- Does not see: does not check that a shape matches the real part, only that it is a closed solid
- Does not see: thin walls and small gaps inside one part are not measured

## manufacturing

### `manufacturing.drill-reach`

A normal drill is long enough. *Calculation.*

- Takes for granted: Jobber length drills with 25 mm of shank in the chuck.
- Takes for granted: A 118 degree point.
- Does not see: Does not include a drill guide on top of the part; the fixture checks do.
- Does not see: Does not check room for the drill press head.

### `manufacturing.hole-accuracy`

The shop can place holes as accurately as they need. *Calculation.*

- Takes for granted: A clearance hole may be off by the hole size minus the screw size.
- Takes for granted: The mating hole is exactly in place. If it is drilled by hand too, this is optimistic.
- Takes for granted: The screw goes into a nut. Into a thread it forgives only half: the job cards count that.
- Does not see: Only holes that name their screw say what they need; the others are counted, not judged.
- Does not see: Uses the accuracy in the team profile, which is an assumption until the team measures it.

### `manufacturing.hole-edge`

Holes keep enough material around them. *Heuristic.*

- Takes for granted: Edge distance in aluminum: 2 x diameter wanted, 1.5 x is the least (NASA RP-1228).
- Takes for granted: Polycarbonate: 2.5 x wanted (estimate), 2 x is the least (sheet maker).
- Takes for granted: Holes over 13 mm are judged by the metal left beside them: 6 mm wanted, 3 mm is the least.
- Takes for granted: Across a tube, 1.5 x diameter is enough, because the side wall backs up the edge (estimate).
- Does not see: Looks at the drilled face only, not at the far wall of a tube.
- Does not see: Does not calculate stress.

### `manufacturing.hole-size`

Holes are the right size for their threads and screws. *Calculation.*

- Takes for granted: The tap drill is the one in the catalog's thread table. Another size is an error when it leaves under half the thread's height, or over all of it (1.0825 x pitch, ISO 68-1).
- Does not see: Does not know how the hole is really drilled; a worn drill cuts large.

### `manufacturing.part-names`

Different parts have different names in the shop. *Exact.*

- Does not see: Compares names only; it cannot tell whether a name is a good one.

### `manufacturing.plate-size`

Plates stay within the team's size limits. *Exact.*

- Does not see: Uses the longest side only.

### `manufacturing.print-size`

Printed parts fit a printer. *Exact.*

- Does not see: Tries upright orientations only, not tilted ones.
- Does not see: Does not add a brim or supports.

### `manufacturing.print-walls`

Printed walls are thick enough to print. *Mesh.*

- Takes for granted: A wall needs at least two nozzle widths, and three to be worth having.
- Takes for granted: A floor, which is layers on top of each other, needs two (estimate).
- Does not see: Samples the surface, so a very small thin spot can be missed.
- Does not see: Does not judge strength.

### `manufacturing.process`

Every process is one the team can do. *Exact.*

- Does not see: Trusts each part's own list of processes.
- Does not see: Does not judge how hard a permitted process is.

### `manufacturing.stock`

The raw material is on the team's rack. *Exact.*

- Takes for granted: A part may use a full stock length; the saw kerf and end trim are not subtracted.
- Does not see: Does not count how much stock is left.
- Does not see: Plate length is limited by manufacturing.plate-size.

### `manufacturing.tapped-wall`

Threads have enough metal to hold. *Calculation.*

- Takes for granted: Pull-out = pi x pitch diameter x shear strength x length / 3 (NASA RP-1228), in 6061-T6.
- Takes for granted: A shaft end needs 1.5 mm of metal round its thread (estimate).
- Does not see: Counts full threads through the wall; chamfers and burrs are ignored.
- Does not see: Does not know the load on the screw.

## motion

### `motion.hard-stops`

Something solid stops every joint at both ends of its travel. *Mesh.*

- Takes for granted: whatever the moving side meets first at, or just past, the limit is the hard stop
- Takes for granted: a stop may sit up to 10 degrees or 25 mm past the limit used by the software (estimated)
- Takes for granted: a joint that turns 360 degrees and no more is taken to turn for ever, and needs no stop
- Takes for granted: a part is made to be a stop when its own name says stop or bumper, as those of stop_block do
- Does not see: does not check that the stop is strong enough, or that it loads the frame instead of a shaft
- Does not see: stops inside a cylinder, gas spring or gearbox are not seen
- Does not see: looks with the other joints at home

### `motion.limits`

Every pose stays within the joint limits. *Exact.*

- Does not see: checks the numbers only; a limit that no hardware enforces is a matter for motion.hard-stops

### `motion.travel`

Nothing collides while one joint moves. *Mesh.*

- Takes for granted: the other joints stay at home
- Takes for granted: parts are rigid; belts, wires and soft parts do not move out of the way
- Takes for granted: a joint that turns 360 degrees or more is searched for one turn, unless another joint follows it
- Does not see: a very shallow or brief touch between the last samples can be missed; the finding states how deep
- Does not see: pairs whose join declares an overlap, and reference parts such as game pieces, are not followed
- Does not see: wires, hoses and game piece paths are not followed unless they are modelled as parts
- Does not see: a hard stop that is nearest at its own end of travel is not named, even if it is close before that
- Does not see: parts side by side are named if their gap stays under 1 mm and no join holds them together
- Does not see: bearings, wheels, spacers, washers, belts and chain are taken to be made to run along other parts

### `motion.two-joints`

Nothing collides when two joints move at once. *Mesh.*

- Takes for granted: any combination of two joint values can happen
- Takes for granted: every other joint stays at home
- Does not see: steps are coarser than for one joint: an overlap up to about 5 mm deep can be missed
- Does not see: three or more joints moving at once are looked at only in the named poses
- Does not see: the ranges in a finding are a box round the collision, so some values inside them may be safe
- Does not see: what turns full circles and is round to within 2.5 mm is left out: its angle changes nothing

## performance

### `performance.bearing-life`

Bearings can take their declared load and speed. *Calculation.*

- Takes for granted: ball bearings, clean and in line, under a steady radial load (ISO 281)
- Does not see: shock, side thrust, dirt and a bearing pressed crooked shorten life and are not included
- Does not see: life is judged only when the duty gives life_hours, and load only when it gives loads
- Does not see: looks only at separate bearings, not at those inside a gearbox or the supports= of a dead axle

### `performance.shaft-strength`

Shafts are strong and stiff enough for their declared loads. *Calculation.*

- Takes for granted: the declared loads are the worst steady loads
- Takes for granted: the shaft really is the alloy named in the design; suppliers do not always say, so ask
- Takes for granted: bearings are knife edges at the middle of their width, and hold no moment
- Takes for granted: the output socket of a gearbox holds a shaft as one bearing would
- Does not see: fatigue, shock, hard stops, keyways and set screw dents are not included
- Does not see: stress peaks at the edges of grooves and drilled holes are not included; the lost material is
- Does not see: a shaft with no declared loads is named, not judged
- Does not see: does not judge how far a shaft may lean in a bearing; the angle is in the finding's data

### `performance.shaft-support`

Loaded shafts run on exactly two bearings, close to the load. *Exact.*

- Takes for granted: every bearing is joined to its shaft with on_shaft, or the supports are named in the duty
- Takes for granted: the output socket of a gearbox holds a shaft as one bearing would
- Does not see: looks only at shafts with a declared ShaftDuty
- Does not see: does not know whether the plates that hold the bearings are stiff
- Does not see: power.shaft-support counts bearings too, and is listed instead when both find the same fault
- Does not see: does not check that the shaft cannot slide out endways

### `performance.tipping`

The robot stays on its wheels at full grip, in the poses it drives in. *Calculation.*

- Takes for granted: the declared Stance is right about the wheel positions and the grip
- Takes for granted: the robot is rigid
- Does not see: runs only when a Stance is declared; robot.tipping judges every pose with a standard grip instead
- Does not see: bounce, slopes, contact with other robots and a mechanism in motion are not included
- Does not see: unless the Stance lists poses, the joints are moved through their travel to find the worst place, one joint at a time and in steps of 15 degrees; that can miss a place that is slightly worse

### `performance.wheel-speed`

Wheels do not spin faster than their makers allow. *Calculation.*

- Takes for granted: the declared speed is the fastest the shaft can turn, whatever the software does
- Does not see: finds catalog wheels only; printed and turned flywheels are not judged
- Does not see: does not check balance, guards, or how a soft wheel grows as it spins

## power

### `power.arm-on-gearbox`

An arm does not hang on a gearbox's output shaft. *Exact.*

- Takes for granted: two bearings outside the gearbox are enough to carry an arm's shaft
- Does not see: looks only at gearboxes whose use is "arm" or is not given
- Does not see: a hub on the same shaft as a sprocket, pulley or gear is taken to belong to it
- Does not see: power.shaft-support covers every other output shaft that has no second bearing

### `power.belt-length`

Each belt exists and fits its pulleys. *Calculation.*

- Takes for granted: the shafts may be up to 0.08 mm too far apart, or 0.51 mm too close, for the belt
- Does not see: belts vary in length: Gates allows about 0.25 mm of centre distance for a belt under 500 mm
- Does not see: looks at the home pose only
- Does not see: does not know about a tensioner that is not drawn

### `power.belt-load`

Each belt and chain can carry its pull. *Calculation.*

- Takes for granted: in a jam a motor pushes at its full current limit, and no friction helps
- Takes for granted: a chain may carry its working load: the lowest that a maker of that size gives
- Takes for granted: Gates' tables are for belts that run for years, so more than that wears a belt out and does not snap it
- Takes for granted: a chain that makes one joint follow another carries the weight behind it, or holds what it moves when that runs into something head-on
- Does not see: a shock, such as an arm that lands on its hard stop, can pull several times harder
- Does not see: a connecting link, a turnbuckle and a chain tab may be weaker than the chain; nobody publishes what they carry
- Does not see: does not count what the belt was tightened to

### `power.belt-match`

Belts and chain match their pulleys and sprockets. *Exact.*

- Does not see: trusts the catalog for tooth shape and width

### `power.belt-path`

Each belt and chain can run round its wheels. *Exact.*

- Takes for granted: a belt or chain is tight and runs straight from wheel to wheel
- Does not see: looks at the home pose only
- Does not see: other parts in the way are found by the interference check, not here

### `power.bore-fit`

Everything on a shaft fits it. *Exact.*

- Takes for granted: a bore within 1.5 mm of a shaft's centre line is meant to be on that shaft
- Takes for granted: a wheel, bearing or collar with over 0.3 mm of play is on the wrong shaft (estimated)
- Does not see: uses nominal sizes: real 1/2 in hex varies by several hundredths of a millimetre

### `power.chain-adjuster`

A long chain can be tightened. *Heuristic.*

- Takes for granted: a chain with a straight run over 18 in needs a tensioner: a rule of thumb from FRC teams, see docs/research/07. Chain wears in and gets longer
- Takes for granted: a turnbuckle in the chain, or a third wheel that only guides it, can tighten it
- Does not see: a slot or a cam that moves a shaft is not seen
- Does not see: a shorter chain between holes that were drilled by hand needs a way to tighten it too
- Does not see: does not look at belts, which hardly stretch, but whose shafts can still be too close

### `power.chain-length`

Each chain closes and fits its sprockets. *Calculation.*

- Takes for granted: the shafts may be up to 0.46 mm too far apart, or 1.52 mm too close, for the chain. The second number is an estimate
- Does not see: new chain stretches as it wears in, so leave a way to adjust it
- Does not see: looks at the home pose only
- Does not see: does not know about a tensioner or turnbuckle that is not drawn

### `power.chain-teeth`

A chain between two sprockets that are both bolted down meets the teeth of both. *Calculation.*

- Takes for granted: whole links have to fit from a tooth of the one sprocket to a tooth of the other. A sprocket on a motor or on a bearing turns until they do, and one that is bolted to an arm, a claw or the frame cannot
- Takes for granted: under 0.5 degrees is less than what holes that are drilled by hand give anyway (our own estimate)
- Takes for granted: a turnbuckle or a cam takes up what is left over in its own run, and not in the other one
- Does not see: looks at the pose at home. With the right ratio, all other poses are the same
- Does not see: looks at one chain at a time, and not at two that are tied to one shaft
- Does not see: does not know which way round a sprocket is really bolted on: it can fit its holes in several ways
- Does not see: chain that wears gets longer, and then what it holds sinks

### `power.coplanar`

Pulleys and sprockets are in line. *Exact.*

- Takes for granted: a belt can wander by the space left between the flanges
- Takes for granted: the 0.25 degree limit is from Gates, for toothed belts; it is used for chain as well
- Does not see: compares the shafts as drawn; it does not see bent plates or loose bearings

### `power.follower-ratio`

Each joint that follows another is turned by its chain or gears as its ratio says. *Exact.*

- Takes for granted: a chain, toothed belt or gear never slips
- Does not see: looks at the pose at home, where a chain that is clamped to something runs as it is drawn
- Does not see: a joint that follows through a linkage is not looked at: its bars are the reason that it follows
- Does not see: does not know a rope or a rack that makes a joint follow

### `power.gear-spacing`

Meshing gears are the right distance apart. *Exact.*

- Takes for granted: up to 0.076 mm of extra distance is the clearance WCP recommends
- Takes for granted: more than 0.25 mm of extra is too loose for 20DP teeth (estimated)
- Does not see: only gears joined with mesh_gears are checked
- Does not see: holes drilled by hand are rarely this accurate: drill both from one printed template

### `power.limits-to-set`

Someone sets each motor's current limit in the robot code. *Exact.*

- Does not see: nothing here can read the robot code: a person has to compare it with this list

### `power.loop-fit`

Belts and chains fit although their holes are drilled by hand. *Calculation.*

- Takes for granted: each hole that one printed guide drills, and each hole that is marked by hand, is off by as much as team/profile.yaml says, and both shafts of a belt or a chain can be off in opposite directions
- Takes for granted: a belt or a chain fits within the limits of `power.belt-length` and `power.chain-length`, and an idler, a cam or a turnbuckle adds to that. An idler and a cam can also be taken off
- Takes for granted: an idler moves as far as `Adjuster` declares. The hole of its own screw, or of a cam's, may be as far off as a mark made by hand
- Does not see: does not try whether one guide can drill the holes for both shafts. `frc-cad package` does
- Does not see: does not count the room of a gearbox's screws in their holes, in which it can be pushed
- Does not see: does not move the idler or the cam, so another part may be in its way before it has gone that far
- Does not see: a chain gets longer as it wears

### `power.motor-current-limit`

Every motor has a current limit it can survive. *Exact.*

- Takes for granted: with no limit given, the SPARK runs at its default, taken from the catalog
- Takes for granted: failing REV's stall test in under 10 s makes it an error, not a warning (estimated)
- Does not see: reads the limit written in the design; it cannot see what the robot code sets
- Does not see: a limit within REV's range does not prove that the motor stays cool in long use
- Does not see: power.planetary-torque and power.belt-load say what each limit protects

### `power.motor-strength`

Each motor can move what is really drawn, at its current limit. *Calculation.*

- Takes for granted: each part weighs what its catalog entry or its material says, and a part that nobody weighed weighs at most what it would in solid steel
- Takes for granted: under 1.25 times the load is tight. That is our own number, the same one that frccad.select.gearbox uses: it has to cover friction, a low battery, wear, and getting up to speed
- Takes for granted: each gear set of a MAXPlanetary passes on 90% of the torque, unless team/profile.yaml sets limits.planetary_stage_efficiency (estimated)
- Takes for granted: belts, chains, single gears and bearings lose nothing
- Does not see: looks at weight only: a push from a game piece, a wall or another robot is not in it
- Does not see: does not say how fast it moves; the generators and frccad.sim do
- Does not see: knows no springs or counterweights that are not drawn as a weight
- Does not see: knows only the load that is drawn on a moving part or declared with frccad.calc.loads.Carries
- Does not see: a rope pulls on the layer that it is drawn on

### `power.planetary-brake`

A MAXPlanetary brake is used where REV allows it, and holds the load. *Calculation.*

- Takes for granted: REV's 150 in-lb is a working limit, so no more safety factor is put on the brake itself
- Takes for granted: safety factor 1.5 on permanent twist of the output shaft (estimated)
- Does not see: knows the load from the masses that are drawn on a joint, and from load_torque_nm if that is more; a rope with nothing declared on it has only load_torque_nm
- Does not see: sudden loads on a stopped mechanism are not included; REV gives no figure for them

### `power.planetary-stack`

MAXPlanetary cartridges are in an order and combination REV allows. *Exact.*

- Takes for granted: the chart applies at the default SPARK current limit, as REV says
- Does not see: REV has no chart for stacks with a 2:1 cartridge, so those are never passed as allowed
- Does not see: a NEO 2.0 is judged by the NEO column, because REV's chart was drawn before that motor

### `power.planetary-torque`

The motor can move the load, and gears and output shaft survive a jam at its current limit. *Calculation.*

- Takes for granted: a jam lets the motor push at its full current limit, and friction in the gearbox takes none of it
- Takes for granted: safety factor 2 on REV's breaking loads, unless team/profile.yaml sets limits.planetary_safety_factor (estimated)
- Takes for granted: safety factor 1.5 on permanent twist of the output shaft (estimated)
- Takes for granted: when it moves a load, each gear set passes on 90% of the torque, unless team/profile.yaml sets limits.planetary_stage_efficiency (estimated)
- Does not see: shows only that the load can be moved, not how fast; frccad.select.gearbox works that out
- Does not see: a roller or flywheel may leave out load_torque_nm, and is then not compared with its motor
- Does not see: looks at the load that the design was planned for; power.motor-strength weighs what is drawn
- Does not see: steady torque only: shock from hitting a hard stop at speed, and side load, can break it sooner
- Does not see: a shaft is checked in twist only where it joins the gearbox directly; bending is a separate check

### `power.retention`

Shafts, bearings and wheels cannot slide along the shaft. *Exact.*

- Takes for granted: a collar, a snap ring in its groove, a press fit or a thread holds in both directions
- Takes for granted: a face joined with mount() stops its part from moving through that face, and nothing else
- Takes for granted: parts next to each other on a shaft stop each other
- Takes for granted: a hub joined to a tube is fastened to it; power.torque-path says where nothing shows that
- Does not see: does not check whether a collar or screw is strong enough
- Does not see: stops that are not joined or not on the shaft are not seen; tag the part 'retained' for those

### `power.shaft-support`

Each turning shaft runs in two fixed bearings. *Heuristic.*

- Takes for granted: the output socket of a gearbox supports a shaft like a bearing
- Takes for granted: a bearing is fixed when a join connects it to something that is not on the shaft
- Does not see: does not check how far apart the bearings are; frccad.calc.shafts gives the bending

### `power.torque-path`

Every motor turns a load, and every load is turned by a motor. *Exact.*

- Takes for granted: wheels, rollers and flywheels are loads, and so is anything tagged 'load'; tag idlers 'idle'
- Takes for granted: hex, spline, keyed and pressed bores carry torque; plain round bores and bearings do not
- Takes for granted: a part bolted to a driven hub turns with it
- Takes for granted: a roller tube turns with a round hub in it when a screw goes through both, or when a tag on the tube says what holds it, such as 'retained: two 10-32 screws in each hub'
- Takes for granted: a part joined to a strand of a chain is pulled along when a joint moves it past the wheels
- Does not see: does not check direction, ratio or strength
- Does not see: does not know that a key or a coupling is missing from its slot

### `power.wrap`

Enough teeth are engaged. *Calculation.*

- Takes for granted: Gates derates a belt with fewer than 6 teeth in mesh and says to redesign it below 3
- Takes for granted: 120 degrees is the usual rule for chain, not a supplier's limit
- Takes for granted: a wheel tagged 'idle', or free to turn on a bearing, carries no torque, so any contact is enough
- Does not see: does not calculate load; use frccad.calc.transmission.rate_belt for that

## procurement

### `procurement.supply`

Every bought part can be bought, or is in the shop. *Exact.*

- Takes for granted: a part is for sale unless the catalog says that it is discontinued or out of stock
- Does not see: the catalog's word is as old as the day it was read; look at the shop's page before you order
- Does not see: does not know what other robots and projects need from the same shelf
- Does not see: the tube, sheet, bar and filament that parts are made from are judged by manufacturing.stock

## robot

### `robot.access`

Space kept for service is really clear. *Mesh.*

- Takes for granted: a Zone interface marks space that must stay clear, such as the way a battery comes out
- Takes for granted: a part tagged 'removable' comes off first, so it does not block
- Takes for granted: a part joined to the zone itself belongs there
- Does not see: only checks zones that parts declare; a missing zone is noticed only for a battery
- Does not see: does not follow a hand, a tool or a part along a bent path

### `robot.centre-of-gravity`

Where the centre of gravity is, and how far it moves. *Calculation.*

- Takes for granted: game pieces are not carried
- Does not see: parts with no known mass are left out, which moves the result by an unknown amount
- Does not see: moves one joint at a time from each named pose, to both ends and every 45 degrees

### `robot.ground-clearance`

Nothing drags on the floor or goes through it. *Mesh.*

- Takes for granted: the floor is flat at z = 0
- Takes for granted: parts that touch the floor in every pose are wheels
- Does not see: ramps, bumps and carpet seams are not considered; the season decides how much clearance they need
- Does not see: wheel wear, frame sag and carpet compression are not included
- Does not see: runs only when three or more parts touch z = 0

### `robot.mass`

The mass of the robot is known. *Calculation.*

- Takes for granted: catalog masses are for the part as sold
- Takes for granted: made parts are solid stock of one material
- Does not see: wire, tape, zip ties, paint and any screws that are not modelled are not included
- Does not see: does not compare the mass with a limit; the season rules and the subsystem contracts do

### `robot.representation`

How true the shapes are. *Exact.*

- Does not see: reports what each part says about its own shape

### `robot.tipping`

The robot does not tip itself over. *Calculation.*

- Takes for granted: wheels grip up to 1.3 times the robot's weight (provisional, from team 971's range), unless a Stance declares their grip
- Takes for granted: in poses that a Stance does not list the robot stands still
- Takes for granted: the floor is level carpet and the robot is rigid
- Takes for granted: parts that touch z = 0 in every pose are its feet
- Does not see: contact with other robots, ramps, bumps and moving a mechanism quickly are not included
- Does not see: moves one joint at a time from each named pose, to both ends and every 45 degrees
- Does not see: needs every mass; missing ones are reported by robot.centre-of-gravity
- Does not see: wheel contact points are read from the mesh, to within about 3 mm

## rules

### `rules.bumpers`

Bumpers. *Mesh.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.control`

Robot controller, radio and signal light. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.extension`

Reach and height during a match. *Mesh.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.fabrication`

Item cost and when parts were made. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.motors`

Allowed motors, and how many. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.package`

The season package itself. *Exact.*

- Does not see: it knows whether a person has reviewed the package, not whether the package is right

### `rules.person`

Rules that a person must check. *Exact.*

- Does not see: the program does not judge these at all; it only keeps the list

### `rules.play`

Game rules that limit the design. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge
- **It judges nothing today.** Every rule of this topic is for a person: see `rules.person`.

### `rules.pneumatics`

Compressed air. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge
- **It judges nothing today.** Every rule of this topic is for a person: see `rules.person`.

### `rules.power`

Battery, breakers and wires. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.safety`

Sharp edges, traction and other hazards. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge
- **It judges nothing today.** Every rule of this topic is for a person: see `rules.person`.

### `rules.size`

The starting size and the robot perimeter. *Mesh.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

### `rules.weight`

The weight limits. *Exact.*

- Takes for granted: the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS
- Does not see: the season package is a summary; the game manual and its Team Updates decide
- Does not see: rules.person lists what this check cannot judge

## structure

### `structure.bearing-holes`

Every bearing suits the hole it sits in. *Exact.*

- Takes for granted: a bearing is a part with a seat and a bore interface
- Takes for granted: a hole from 0.15 mm too small to 0.1 mm too large holds the bearing (estimated)
- Takes for granted: with more than 0.5 mm of play the hole does not locate the bearing (estimated)
- Does not see: uses nominal sizes; how tight a real hole comes out must be tried on scrap
- Does not see: sees holes made with drill(), hole patterns and Bore interfaces, but not holes cut in build()

### `structure.claims`

Second joins are true: bearings share a line and faces meet. *Exact.*

- Takes for granted: the first join on a part places it, so only later joins can be false
- Does not see: compares the interfaces the parts declare, so an interface in the wrong place is missed
- Does not see: does not check rotation about the join's own axis, except where hole patterns meet
- Does not see: a part held by one join only has no claim to check

### `structure.connected`

Every part touches something, and everything is one assembly. *Mesh.*

- Takes for granted: surfaces within 0.1 mm touch
- Takes for granted: a shaft joined to a bore that fits is held by it, across the clearance of the fit
- Takes for granted: a simplified shape may leave out its bearing, so up to 1.5 mm to its shaft is ok
- Does not see: touching is not the same as being fastened: a part resting on another counts as held
- Does not see: looks only at home and the named poses

### `structure.contact`

Faces that are joined really touch. *Mesh.*

- Takes for granted: a join with contact="touch" and no gap means that two flat surfaces meet
- Does not see: one point of contact is enough; it does not measure how much of the faces meet
- Does not see: joins with a gap, joins that slide, and joins marked clear are not looked at
- Does not see: a part that only lines up with another, such as a plug with its tube end, need not touch it

### `structure.empty-holes`

Every hole has something in it. *Mesh.*

- Takes for granted: a hole whose reason starts with 'open' is meant to stay empty
- Takes for granted: a bought part's holes matter only when a join uses that hole pattern
- Takes for granted: a part with one mounting hole and room kept behind the panel, such as a light, fills that hole
- Does not see: any material in the hole counts, so a screw that is too short or the wrong size is not noticed
- Does not see: screws that nobody has modelled are reported as empty holes
- Does not see: the holes of a part that comes fitted to a bought assembly are not looked at

### `structure.fits`

Every shaft suits the bore it is joined to. *Exact.*

- Takes for granted: more than 0.5 mm of play means the bore does not locate the shaft (estimated)
- Takes for granted: a join marked clear is meant to be loose
- Takes for granted: a washer or spacer may be loose, while 50% of its rim still presses when it hangs to one side (estimated)
- Does not see: uses the sizes the parts declare, not machining tolerances
- Does not see: does not check that a shaft is held along its length
- Does not see: how far a screw goes into its thread is judged by fastening.engagement

### `structure.hole-alignment`

Holes that meet line up closely enough for the screw. *Exact.*

- Takes for granted: holes with no named screw may be 0.25 mm apart
- Takes for granted: a pattern with fewer holes may bolt to part of a larger pattern
- Does not see: uses nominal positions; the shop's drilling error comes on top of any miss found here
- Does not see: slots are treated as round holes
