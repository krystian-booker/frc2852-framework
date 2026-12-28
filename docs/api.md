# API reference

<!-- Written by `uv run frc-cad docs`. Do not edit; change the code or the catalog. -->

One line for each function and class. This page is long, so search it. `*` means that what follows is given by name, and `=` that it may be left out. The docstring has the units, the sources of the formulas, and examples.

## Building

### `frccad.core.assembly`

Assemblies: parts joined by their interfaces.

- `AssemblyError`: The assembly was described in a way that cannot be built.
- `Joint(name, kind, lower, upper, home=, follows=, ratio=, offset=)`: A powered or free motion about, or along, the Z axis of the interface that is joined *to*.
  - `.curve()`: (value, real degrees or mm) in small steps, when :meth:`motion` is not simply the value.
- `Ref(node, name, local=)`: One interface of one node, optionally moved along its own axes.
  - `.frame`: The interface in its node's coordinates.
- `Join(moving, fixed, link, style, places, joint=, contact=, note=)`: A relationship between two interfaces.
- `Node(name, item, parent, fixed_at=, placed_by=, tags=)`: A part or subassembly in its place in the tree.
- `Placed(path, part, frame, node, moves_with, tags)`: One part instance in world coordinates, at one pose.
- `Note(text, said_by)`: Something a person must know, and the assemblies that say it: `"fl/drive"`, or `""` for the top.
- `Assembly`: A named group of parts and other assemblies.
  - `.add(item, name=, *, at=, tags=)`: Put a part or subassembly in the tree.
  - `.mount(moving, onto, *, gap=, turn=, joint=, contact=, note=)`: Put one face against another, their Z axes opposed.
  - `.on_shaft(moving, along, *, at=, turn=, flip=, joint=, contact=, note=)`: Put two axial interfaces on one line: a bearing on a shaft, or a shaft in a bearing.
  - `.expose(name, ref)`: Offer an inner interface to whoever uses this assembly.
  - `.configure(name, **joints)`: Name a pose, such as `configure("deployed", pivot=95)`.
  - `.interface(name)`: An exposed interface, in this assembly's coordinates with all joints at home.
  - `.joints(prefix=)`: Every joint in the tree by path, such as `"intake/pivot"`.
  - `.pose(values=)`: The value of every joint for `"home"`, a named configuration, or a partial set of values.
  - `.beyond_limits(values=)`: What to say about each joint that this pose puts outside its limits.
  - `.locate(node, pose=, prefix=)`: Where a direct child sits in this assembly's coordinates.
  - `.parts(pose=, at=)`: Every part instance in world coordinates.
  - `.find(path)`: The node at a path such as `"intake/roller/shaft"`.
  - `.all_joins(prefix=)`: Every join in the tree, with the path of the assembly that owns it.
  - `.describe()`: What someone who builds on this has to know, for generators that can tell.
  - `.all_notes()`: The notes of this assembly and of every one inside it.
  - `.claim_error(join, pose=, prefix=)`: How far a join is from being true: (distance in mm, angle in degrees).
  - `.axial_overlap(join)`: Length of shaft actually inside the bore, or None when the join is not a shaft in a bore.

### `frccad.core.frames`

Rigid placement in space, without loading the CAD kernel.

- `Frame(matrix)`: An immutable rigid transform.
  - `.looking(origin, z, x=)`: A frame at `origin` whose Z axis points along `z`.
  - `.rotation(axis, degrees)`: A rotation about an axis through the origin, by the right-hand rule.
  - `.shifted(x=, y=, z=)`: Moved along this frame's own axes.
  - `.turned(degrees, axis=)`: Rotated about one of this frame's own axes.
  - `.flipped()`: Turned over about its own X axis, so Z points the other way.
  - `.mirrored(plane=)`: The position reflected in a world plane, kept right-handed so it is still a real placement.
  - `.angle_to(other)`: The single rotation, in degrees, that separates two orientations.
  - `.axis_offset(other)`: How far two Z axes are from being one line: (distance in mm, tilt in degrees).
  - `.to_location()`: The same placement as a build123d `Location`.
  - `.rounded(places=)`: A stable, hashable form for cache keys and comparisons.

### `frccad.core.interfaces`

Named mechanical interfaces: how parts say what connects to what.

- `Profile`: Cross-section of a shaft or bore.
- `Hole(diameter, depth=, thread=, for_fastener=, screw=, set_by=)`: One hole as it exists in a part.
- `Face(size_x=, size_y=)`: A flat mounting face, centred on the frame.
- `HolePattern(points, hole, pilot_diameter=, pilot_height=)`: Holes in a flat face, at (x, y) in the frame.
  - `.grid(nx, ny, dx, dy, hole)`: A rectangular grid centred on the frame.
- `Shaft(profile, size, length, standard=, corner=)`: A male shaft.
- `Bore(profile, size, length, drives=, standard=)`: A hole that accepts a shaft.
- `Port(connector, clearance=, signals=)`: An electrical connector.
- `Zone(size, why)`: A box of space that must stay clear, centred on the frame in X and Y and extending along +Z.
- `Fit(ok, reason, clearance=, details=)`: A reason two interfaces do or do not go together.
- `check_fit(a, b, tol=)`: Whether two interfaces can physically mate.

### `frccad.core.part`

Parts: the leaves of an assembly.

- `LOD`: Level of detail.
- `Representation`: What the geometry really is.
- `Part(name=, color=)`: Base class for everything with a shape.
  - `.catalog_id`: The catalog component this part represents, when it is a bought part.
  - `.comes_with`: The bought unit this is a moving piece of, such as a swerve wheel.
  - `.geometry_inputs()`: Anything outside the parameters that the geometry depends on, such as a CAD file's checksum.
  - `.interfaces()`: Every named connection point, in the part's own coordinates.
  - `.build(lod)`: Create the geometry in the part's own coordinates.
  - `.mass_properties()`: Mass and centre of mass.
  - `.parameters()`: The values that define this part.
  - `.key`: A short fingerprint of what the part is.
  - `.bounds()`: Lowest and highest corner in part coordinates.
- `settled(parts)`: Nobody changes these parts in here, so :meth:`Part.interface` builds the table of each only once.
- `class_name()`: The class with its module, because two designs may each have their own `SidePlate`.
- `Mirrored(base, part_id=)`: The mirror-image version of a part, reflected in its own XZ plane (left becomes right).

### `frccad.core.features`

Parts the team makes, described by the operations that make them.

- `Process`: Manufacturing processes.
- `DrilledHole(face, x, y, hole, through=, process=, reason=)`: A hole in a named flat face.
- `EndCut(end, angle=, face=)`: A saw cut at one end.
- `HoleConflictError`: Two different holes were asked for in the same place.
- `MadePart(part_id=, material=, holes=)`: A part made by the team from stock.
  - `.faces()`: Named machinable faces.
  - `.stock()`: What to take from the rack: at least `form` and `length`.
  - `.processes()`: Every process needed to make this part.
  - `.shop_notes()`: Lines for this part's own job card, such as "Turn the outside only after both hubs are in".
  - `.drill(face, x, y=, hole=, *, through=, reason=, process=)`: Add a hole.
  - `.as_cut()`: The part as it lies on the bench: what the shop cuts, measures and drills.
  - `.mirror_image()`: The other hand of this part, reflected in its own XZ plane, as a part of the same kind.
  - `.other_hand()`: Fields, other than holes, that differ in the mirror image.
- `made(part)`: The part the shop makes: the part itself, or the other hand of a :class:`Mirrored` one.

### `frccad.design`

A design file: one Python function that returns an assembly, and what the checks need to know about it.

- `DesignError`: The design file, its function or a parameter is wrong.
- `Design(assembly, season=, circuits=, contract=, subsystem=, confirmed=, motor_limit=, poses=, settings=, target=, files=)`: An assembly with the facts that a solid model cannot show.
  - `.changed`: The settings in words: `length=12in, wheels=6`.
  - `.label`: What a picture has to say, because two designs can hold an assembly of one name.
  - `.validate(*, only=, season=, team=, run=)`: Run the checks with everything this design declares.
- `load_design(target, settings=)`: Import the target, call its function with `settings`, and return the design.
- `available(root=)`: Every design in the `designs` folder, by the short name the commands accept.
- `project_root(start=)`: The nearest folder, here or above, that holds `designs` or `team`.
- `short_name(target)`: The shortest thing to type for this design: `roller` for `/home/me/robots/designs/roller.py`.
- `output_folder(target)`: `out/<design>` in the project.
- `stamp(target)`: Which version there is now of each file that decides what a design is and what the checks say.
- `how_to_start(root)`: What to do in a folder without designs.
- `arguments(function, settings)`: Turn typed text into the arguments of `function`, following its annotations and defaults.

### `frccad.units`

Units: one internal system, explicit conversion at the edges.

- `lbf_in(value)`: Pound-force inches to newton-metres.
- `psi(value)`: Pounds per square inch to megapascals (N/mm^2).
- `UnitError`: A unit was unknown, or did not measure the expected kind of quantity.
- `unit_dimension(unit)`: The kind of quantity a unit measures, for example `"length"`.
- `to_internal(value, unit, expect=)`: Convert `value` in `unit` to the internal system, optionally checking its dimension.
- `parse_length(text)`: Read `"1/2 in"`, `"1-1/2in"`, `"0.5in"` or `"12.7 mm"` as millimetres.
- `format_length(length_mm, places=)`: Show a length the way the shop reads it: inches first, millimetres alongside.

## Generators

### `frccad.generators.bumpers`

Bumpers for a rectangular frame: two U-shaped halves of plywood and foam that bolt to the frame rails.

- `BumperRules(zone_bottom, zone_top, foam_depth_min, foam_height_min, backing_height_min, depth_max, hard_depth_max, foam_beyond_hard_min, gap_max, estimates=)`: The season's bumper limits, in mm.
  - `.from_season(season, *, allow_estimates=)`: Read the limits from a season package.
- `BumperFoam(component_id=, length)`: A length of bumper foam lying along X, with its inner face at z=0 and its height along Y.
- `GapPad(thickness, hole, size=)`: A printed pad that fills the gap between the frame and the board at a bolt.
- `BumperBoard(estimate=)`: A board of a bumper.
- `bumpers(*, length, width, rules, front_bolts, side_bolts, bolt_height, foam=, backing=, gap=, split=, backing_material=)`: Two equal halves, front and back, round a `length` x `width` frame (outside sizes, X and Y).

### `frccad.generators.cams`

A printed cam that sets how tight a chain between two fixed axes is.

- `CamPlace(middle, screw, along, closer, apart)`: Where a cam takes up the slack of a chain between two sprockets, in the plane of the chain.
- `cam_place(chain, a, b, side=)`: For the run on the left of the way from `a` to `b`, or on the right with a `side` below 0.
- `cam_distance(chain, a, b, off)`: How far apart to draw two sprockets for a cam to make up for `off` mm, either way.
- `tight_distance(chain, a, b)`: How far apart two sprockets are when the chain is exactly tight without a cam.
- `chain_cam(assembly, chain, *, line, plate, driver, driven, middle, side, name=)`: Screw a cam to `plate` that takes up the slack of `chain`.

### `frccad.generators.conveyor`

Rollers in a row that move game pieces along a wall, linked so that one motor turns them all.

- `PieceFlow(surface_speed_m_s, piece_speed_m_s, piece_spin_rpm, pieces_per_second)`: The most that a row of rollers can pass.
- `piece_flow(*, surface_speed_m_s, piece, lanes=, wall_speed_m_s=)`: Speed of the pieces, and how many pass a point in a second at most.
- `surface_speed_for(*, pieces_per_second, piece, lanes=, wall_speed_m_s=)`: The least surface speed, in m/s, at which this many pieces could pass: the opposite of piece_flow.
- `longest_spacing(*, piece, squeeze, wheel, grip=, beside=)`: How far apart two rollers may be so that a ball never loses them both, in mm.
- `grip_needed(*, piece, squeeze, wheel, spacing)`: The friction that both the wheels and the still wall need, to draw a ball under the next roller.
- `hopper_lead_in(*, piece, squeeze, wheel, slope)`: How far the wall must reach back from the first roller to meet a hopper floor that slopes down to it.
- `wall_stiffness(*, thickness, every, piece, material=)`: Newtons that push a flat wall back by 1 mm, halfway between two tubes that are `every` mm apart.
- `Link(option, wide=, idler=)`: A belt or chain between two equal rollers.
  - `.lane`: Length of shaft that one belt needs.
  - `.room(lanes)`: Shaft to leave outside the start plate: `roller(start_outboard=link.room(2))`.
- `plan_link(*, spacing, torque_nm, speed_rpm, kinds=, beside=, idler=, availability=)`: Choose a belt or chain that makes two rollers turn together, at `spacing` mm or a little closer.
- `link_rollers(assembly, first, second, link, *, lane=, plate=, name=)`: Put a pulley on each of two placed rollers, outside the start plate, and run a belt round them.
- `Row(rollers, belts, centres, headings, link, start, end, gap)`: What :func:`roller_row` built.
  - `.wheel`: Diameter of the biggest thing on the rollers.
  - `.spot(x, y)`: A point on the start plate.
- `roller_row(assembly, start, end, *, link, headings, carries, at=, drive=, driven=, turn=, spare=, name=)`: Hang equal rollers between two plates, one `link.spacing` after the other, and link them all.
- `Channel(row, piece, squeeze, side=, lead_in=, lead_out=)`: The space between a row and the wall opposite it.
  - `.out`: +1 when the wall is on the left of the row, -1 when it is on the right.
  - `.bends`: How far the row turns at each roller between two others.
  - `.reach`: From a roller's axis to the wall.
  - `.runs()`: The straight parts: (first roller, last roller, heading), with rollers counted from 0.
  - `.beside(roller, heading, along, out)`: The point `along` mm further than a roller, and `out` mm from the row towards the wall.
  - `.path(*, before=, after=, step=)`: Where the middle of a ball goes while it touches the wall.
- `flat_wall(assembly, start, end, line, *, thickness=, every=, name=)`: A polycarbonate sheet between two side plates, on tubes that hold it from behind.
- `curved_wall(assembly, start, end, *, centre, radius, angles, thickness=, name=)`: A polycarbonate sheet sprung into part of a circle, on tubes behind it.
- `wall(assembly, channel, *, thickness=, curve_thickness=, name=)`: The wall opposite a row: a flat sheet beside each straight part, and a curved one round each bend.
- `Hopper(floor, front, path, rest, back=)`: Walls between the side plates.
- `hopper(assembly, channel, *, slope, height, thickness=, name=)`: The walls of a hopper that feeds a channel whose wall lies level under the first roller.
- `floor_rollers(assembly, channel, *, slope, torque_nm, speed_rpm, count=, drive=, driven=, front=, availability=, name=)`: Driven rollers under the balls, from the end of a channel's wall up at `slope` degrees.
- `front_rollers(assembly, channel, floor, *, torque_nm, speed_rpm, lean=, count=, availability=, name=)`: Driven rollers in a hopper's front wall, over the first roller of the channel.
- `driven_hopper(assembly, channel, floor, *, length, height, front=, lean=, slope=, thickness=, name=)`: The walls of a hopper that holds a heap of balls over :func:`floor_rollers`.
- `Step(at, wheels, blocked_by)`: What a piece touches at one place: the wheels that drive it, and anything else, which is in its way.
- `walk(assembly, row, piece, path, *, across)`: Carry a piece along a path and note what it touches.
- `trouble(steps)`: Where nothing drives the piece, and where something stops it.

### `frccad.generators.drive_wiring`

Power, breaker, hub and controller on the standard swerve drivetrain, with the main wires between them.

- `crossmembers(base)`: X of the middle of the front and of the back crossmember, in inches.
- `power_panel(base)`: One plate on top of the frame that carries the plug, the breaker and the hub.
- `systemcore_on_pan(base)`: Flat on the belly pan, with its sockets up and its nuts under the robot.
- `battery_cables(base, panel)`: 6 AWG from the battery to its plug, through the breaker, and to the hub.
- `hub_channel(base, panel, side, y)`: A place on the `"left"` or `"right"` side of the hub, at this Y on the robot, for one channel.
- `motor_leads(base, panel)`: A red and black pair of 12 AWG from every SPARK Flex to its own channel of the hub.

### `frccad.generators.drives`

A gearbox bolted to a plate, with a pulley or sprocket on its shaft and a bearing beyond it.

- `crossing(assembly, line, face, x=, y=)`: The point on a face where a line crosses it.
- `height_above(assembly, line, face)`: How far along a line, from its start, a face lies.
- `drillable(ref)`: The part a face belongs to, when the team makes it.
- `along_shaft(part)`: How much shaft a part takes up.
- `hex_spacer(length, material=)`: A loose spacer for 1/2 in hex.
- `flange_thickness()`: Of the usual 1/2 in hex bearing: how far it stands out of its plate.
- `efficiency(option)`: The share of the motor's torque that is left at the output when the gearbox moves a load.
- `peak_torque_nm(option)`: What a jam puts on the gearbox's output: see :func:`~frccad.select.gearbox.jam_torque_nm`.
- `pick_together(links, what, **job)`: Choose a gearbox, and the belt or chain after it, that suit each other.
- `easier(attempt, seconds, current_limit_a, load=)`: The smallest changes that make an impossible move possible.
- `works(attempt, *settings)`: Whether a plan can be made.
- `advised(problem, ways)`: The same error, with the changes that were tried and work.
- `pick_link(choice, wanted, what)`: The first of `wanted` that has no problem, or a LookupError that says what to change.
- `no_link(choice, wanted, what)`: Why none of `wanted` will do.
- `GearedDrive(gearbox, link, motor_at, peak_torque_nm)`: A gearbox and a belt or chain that fit together.
  - `.driven_rpm(torque_nm)`: Speed of the driven shaft under a steady torque on it, at the current limit or below.
  - `.limit_note`: What to set in the motor controller, and why.
  - `.bolt_on(assembly, line, plate, *, middle, turn, name, far_plate=)`: Bolt the gearbox to `plate`, with its shaft through it, and return the driver on that shaft.
  - `.plate_on_posts(assembly, line, spot, *, gap, edge, name)`: A small plate round the gearbox's shaft, parallel to the plate of `spot`, on three posts.

### `frccad.generators.drivetrain`

A swerve drivetrain from its outside size: frame, belly pan, four modules, battery and bumpers.

- `Area(centre, size)`: A free rectangle on top of the belly pan, in drivetrain coordinates.
- `SwerveDrivetrain`: What :func:`swerve_drivetrain` returns: an assembly that also knows its main sizes, in mm.
  - `.circuits(prefix=, *, breaker_a=, wire_awg=)`: One circuit for each motor that carries its own controller.
  - `.faces`: The exposed faces of the rails and crossmembers, to mount other mechanisms on.
  - `.free(face, *, above=, inside=)`: The stretches of an exposed face with nothing on them or behind them, in mm along its X axis.
  - `.describe()`: Where to mount other mechanisms, and what to keep clear of.
  - `.wheel_contacts`: Where the wheels touch the floor, for `calc.stability`.
  - `.lowest`: The lowest part that is not a wheel, screws included, and its height above the floor on new tread.
  - `.ground_clearance`: Free height above the floor under everything but the wheels.
- `perimeter_margin(team=)`: How much saw cuts and drill guides may add to the string round a finished frame, in mm.
- `largest_frame(perimeter, team=)`: The length and width to build when the season allows this `perimeter`.
- `swerve_drivetrain(*, length, width, ratio, motor, steer_motor=, wheel=, current_limit_a=, steer_current_limit_a=, wall=, rail_start=, crossmembers=, pan_thickness=, pan_material=, battery=, battery_at=, bumper_rules=, front_bolts=, name=)`: A frame `length` (X) by `width` (Y) over the outside of its rails, with an MK4i in each corner.
- `drill_at(unit, node, face, point, hole, why, through)`: Drill a made part where a point of the assembly lies on one of its faces.

### `frccad.generators.electronics`

Trays, plates and cradles for the control system, and the cables between the devices.

- `Spot(device, x, y, turn=)`: A device and where its centre goes on the tray.
- `Seat(name, x, y, turn, size, holes=, hole=, fastener=, nut=, ties=, height=, screw=)`: The place a tray gives one device.
  - `.post`: Post diameter: the wall round the hole, or round the nut's corners where there is one.
  - `.corners(margin=)`: The footprint on the tray.
  - `.distance(x, y, lip=)`: From a point to the nearest edge of the footprint, made wider by a `lip` on each long side.
  - `.tie_holes()`: Where a plate is drilled for the cable ties: beside the device, close enough to pull it down.
  - `.drilled()`: The middle and the width of each hole that a plate gets for this device.
- `seat_for(name, spot, height=)`: Work out posts, nuts or cable ties from the device's `mount` interface.
- `ElectronicsTray(size, seats, screws, screw=, thickness=, lift=)`: A flat printed plate with a seat for each device.
- `electronics_tray(devices, *, size, screws=, screw=, thickness=, lift=, material=, name=)`: A printed tray carrying `devices`, centred on its own origin with its underside at z=0.
- `fasten_devices(unit)`: Add the screws and nuts that hold the devices of a tray, plate or bracket, and return their names.
- `electronics_plate(devices, *, size=, outline=, thickness=, material=, name=)`: A flat plate, cut by hand, that carries `devices` on its top face.
- `cable(assembly, start, end, *, gauge_awg=, ready_made=, via=, conductors=, straight=, name, tags=)`: A cable between two connectors, through the points `via` in the assembly's coordinates.
- `point_in(x, y, z)`: A point given in inches, for `via`.
- `where_in(assembly, ref)`: Where a port or a face is in the assembly, in inches.
- `WireRun(path, wire, ends=)`: A wire that is drawn, and what each of its ends was put on: a part's path, and its interface there.
- `wire_runs(assembly)`: Every wire in the tree.
- `CircuitWires(power=, unclear=, on_data=)`: The drawn wires of one circuit.
- `circuit_wires(assembly, feeds)`: The drawn wires of each circuit, in order, and the wires from the power hub that no circuit explains.
- `main_wires(assembly)`: The wires that carry the current of the whole robot: battery, plug, main breaker and hub.
- `LightBracket(light, drop=, wall=, apart=)`: A printed shelf that holds a robot signal light beside a post, with room for its terminals under it.
  - `.reach`: From the post to the middle of the light, which leaves room for a rivet tool.
- `radio_mast(assembly, rail, *, at, radio_from, front, radio=, light=, name=)`: A 2 x 1 tube standing on `rail`, with the radio on its front and the signal light behind its top.
- `cradle(device, *, name=, screw=, material=)`: A small tray for one device, with a screw tab at each side.

### `frccad.generators.elevator`

An elevator of nested 1x2 tube stages on REV bearing blocks, lifted by chain from one MAXPlanetary.

- `Stage`: Two uprights with cross tubes between them.
  - `.inside`: Between the uprights.
  - `.uprights`: Each upright, and which way along Y is outward from it.
  - `.face(node, name, point)`: The spot on a part's face nearest to a point in this stage's coordinates.
- `stage(name, *, outside, length, crosses, number=, landing=)`: A frame of 1x2 tube.
- `bearing_blocks(frame, at, *, inward)`: A pair of REV bearing blocks on each upright, reaching towards the next stage in or out.
- `stop_pucks(frame, at, *, inward, over_end=)`: A stop puck on each upright, in the gap to the next stage.
- `slide(assembly, moving, landing, *, joint, gap=)`: Let a stage slide straight up from `landing`, the top of a cross tube it comes to rest on.
- `rear_bar(frame, name, at)`: A cross tube behind the uprights, between two side plates, so that everything can pass in front.
- `idler(frame, tube, face, y, *, out, name, tags)`: A sprocket on a short hex shaft that runs in two bearings, one in each wall of a cross tube.
- `chain_loop(frame, links, on, name, pieces=)`: A chain round two sprockets, with an interface for each straight run.
- `chain_tab(frame, tube, face, y, *, out, beside, name, turnbuckle=, pitches=)`: A plate that takes both ends of a chain, held off a cross tube by a printed block.
- `on_pin(frame, moving, onto, *, x_to)`: Put a pin in a hole, or a hole on a pin, middle to middle, with its X axis pointing along `x_to`.
- `ride(assembly, stage_node, riders, strand)`: Claim that a tab and all that goes with it lies on a strand, at every height.
- `Lift(fixed, stages, joint, travel, drive, model, strands, notes=)`: What :func:`elevator` built.
  - `.motion()`: The motor and gearbox, for `lift` and `travel_time` of :mod:`frccad.calc.elevator`.
  - `.seconds`: The least time from the bottom to a stop at the top, at the current limit throughout.
- `elevator(assembly, *, width, travel, carried_kg, seconds, stages=, legs=, motors=, current_limit_a=, hold_unpowered=, availability=, at=, name=)`: Build a whole elevator into `assembly`: frame, moving stages, bearings, stops, chains and drive.

### `frccad.generators.fastening`

Bolting and riveting parts together: holes, screws, nuts and washers from one hole pattern.

- `FastenError`: The parts cannot be fastened as asked.
- `SlotPattern(travel=)`: Slots along the face's X, given by their middles.
- `Layer(part, start, thickness)`: One wall that the fastener passes through.
- `Gap(start, length, inside, filled=)`: Air between two layers.
- `HoleStack(index, at, layers, gaps, grip, engagement, into)`: What one fastener holds together.
- `Fastening(fasteners=, nuts=, washers=, supports=, stacks=, also_drilled=, notes=)`: Everything `fasten` or `rivet` added, and what it wants you to know.
  - `.needs_crush_support`: Holes where tightening would squeeze a hollow part or bend the joint.
  - `.text()`: A short summary, one line per kind of fastener and one per note.
- `crossings(mesh, origins, direction)`: The solid stretches that parallel rays pass through, as distances from each origin.
- `walls_around(part, point, direction, radius)`: Solid stretches along eight lines set in a circle round an axis, in part coordinates.
- `undrilled(part)`: The same part without its screw holes, so a second look at a hole still finds the material.
- `kind_of(part)`: "metal", "plastic", "wood" or "composite".
- `screw_seat(part)`: How high above its mounting face a boxed device holds the head of a screw.
- `ear(seat, point, direction)`: The material a screw goes through in a boxed device, along a line in the device's coordinates.
- `declared_hole(leaf, axis, *, within=, wall=)`: The hole that a part says it has on a line: (hole, where it starts, which way it opens).
- `nearest_hole(leaf, axis, wall)`: How far beside a line the nearest hole is that runs along it through this wall, and that hole.
- `roomy_hole(screw_thread)`: The clearance hole for a group of screws whose threads somebody else has cut: 7/32 in for a #10.
- `washer_reach(screw_thread)`: How far from its hole's middle a screw on a printed part needs a flat face, in mm.
- `fasten(assembly, pattern, through, *, points=, only=, thread=, head=, into=, head_on=, near_wall=, fit=, washers=, nut=, crush=, length=, threadlocker=, only_here=, reason=, name=)`: Screw parts together through a hole pattern.
- `rivet(assembly, pattern, through, *, points=, only=, diameter=, body=, head_on=, only_here=, name=)`: Rivet parts together through a hole pattern, one wall of each part.
- `mount_and_fasten(assembly, moving, onto, *, also_through=, gap=, turn=, **options)`: `assembly.mount(moving, onto)`, then `fasten` the two together.

### `frccad.generators.idlers`

An idler that makes a belt between two fixed shafts as tight as it has to be.

- `Tightened(plate=, side=)`: A belt that is longer than its two pulleys need, over an idler on `plate` that takes up the rest.
  - `.of(option, *, plate, side)`: What :func:`~frccad.select.transmission.select_drive` found, with an idler.
- `with_room(options, driver, *, nearest=, further=, motor=)`: Those whose pulleys get a belt with an idler, with the shafts moved to where the idler has room.
- `off_by_hand()`: How far the distance of two shafts may be off when both holes are marked by hand, in mm.
- `off_in_a_guide()`: The same when one printed guide drills both holes.
- `one_guide()`: How far apart two shafts can be, about, for one printed guide to drill the holes of both, in mm.
- `needed(away)`: How far off shafts at this distance may be at best, with the holes of both in one plate.
- `idler_distance(belt_id, first, last, away, off=, *, motor=)`: The distance nearest to `away`, in whole mm, at which an idler makes a belt of this kind fit.
- `IdlerTube(room)`: The tube of an idler.
- `belt_idler(assembly, spot, *, middle, belt, name=)`: A short tube on two bearings, on a screw through a plate.

### `frccad.generators.level`

A claw that stays level while its arm swings, without a motor of its own.

- `LevelBuckle()`: REV's turnbuckle, set to an odd number of links.
- `level_length(about)`: The distance from pivot to wrist nearest to `about` that a level chain fits: whole links, in mm.
- `level_gap(ear=)`: The `start_gap` that :func:`~frccad.generators.pivots.pivot` needs, for an ear this thick.
- `ears_apart(width)`: The room between the claw's ears, for an arm `width` mm wide over its two plates.
- `keep_level(assembly, turning, claw, *, arm_faces, ears, mass_kg, reach, teeth=, name=)`: Hang a claw on the end of an arm and run the chain that keeps it level.

### `frccad.generators.linkage`

A four-bar linkage: two bars that swing on the frame, and a coupler between their far ends.

- `LinkageError`: The bars cannot be put together, or cannot reach a position.
- `Mass(kg, x, y, on=)`: Something heavy on one member, at (x, y) with the linkage as drawn.
- `Position(crank_pin, rocker_pin, coupler, rocker, transmission)`: The linkage with the crank turned.
- `FourBar(rocker_pivot, crank_pin, rocker_pin)`: The four corners as drawn, in mm.
  - `.of_lengths(*, rocker_pivot, crank, coupler, rocker, crank_deg, crossed=)`: From the lengths of the bars and the crank's direction.
  - `.at(turn)`: Every corner with the crank `turn` degrees from where it is drawn.
  - `.carried(point, on, turn)`: Where a point of one member goes.
  - `.rates(turn)`: How fast the coupler and the rocker turn, for each degree of the crank.
  - `.limits`: How far the crank can turn either way before the coupler and rocker come into line and it jams.
  - `.dead_points`: Crank angles where the crank and the coupler are in line, so that the rocker stops and turns back.
  - `.torque_nm(masses, turn, up=)`: Torque on the crank that holds the masses still, from the work they do.
  - `.inertia_kg_m2(masses, turn)`: What the masses feel like at the crank.
  - `.check_travel(lower, upper)`: Raise a LinkageError when the crank would jam between two angles.
  - `.problems(lower, upper)`: What makes this a poor linkage over a travel that it can make.
  - `.text(lower, upper)`: The linkage over a travel, in words.
- `FollowingJoint(four=, member=)`: A joint whose angle comes from the crank through the closed loop.
  - `.turned(crank)`: The real angle of this joint in degrees.
  - `.motion(value)`: The turn, in the frame of the join.
  - `.curve()`: (value, real angle) at every half degree of the crank, for programs that cannot call `motion`.
- `bars(length, *, over, stock=, width=, thickness=, material=, end=, brace_at=, name=, part_ids=)`: Two equal bars side by side, `over` mm wide outside, with `length` between the corners.
- `expose_corners(unit, start, end, far)`: Name the four places where the axles go, on a member that you built yourself, such as a tray.
- `room(width, *, driven=)`: How wide an outer member must be inside, round an inner one `width` mm wide.
- `Linkage(four, crank, rocker, crank_face, crank_at, motor_face, plane)`: What :func:`linkage` built.
  - `.weigh(assembly)`: Every part that moves, as a :class:`Mass`, and the names of the parts whose mass nobody recorded.
- `linkage(assembly, four, *, start, end, crank, coupler, rocker, joint, axle_thread=, name=)`: Hang three members on a frame that is already placed, and close the loop.
- `plan_linkage_drive(four, masses, lower, upper, *, seconds, motor_at, up=, **more)`: Choose a gearbox and chain that move the masses from one crank angle to the other in a given time.
- `drive_linkage(assembly, made, drive, *, turn=, cam=, name=)`: Bolt a sprocket to the crank and the gearbox to the frame's end side, and run the chain between them.

### `frccad.generators.pivots`

An arm that swings on a fixed axle, turned by a chain and a sprocket bolted to the arm.

- `Pivot(axle, start, arm, arm_start, arm_end, joint, span, arm_from, arm_to)`: What :func:`pivot` built.
- `pivot(assembly, arm, *, start, end, arm_start, arm_end, joint, start_gap=, axle_thread=, name=)`: Hang an arm between two uprights that are already placed.
- `dead_axle(assembly, start, end, *, thread=, name)`: A 1/2 in hex axle between two plates, screwed to both through its tapped ends, so it does not turn.
- `axle_spacers(assembly, axle, low, high, *, name)`: Three loose spacers that keep the arm in its place along a dead axle.
- `uprights_apart(width, start_gap=)`: The least room between the uprights for an arm `width` mm wide over its two plates.
- `plate_face(arm, name)`: What an assembly exposes under a name, when it is the face of a plate.
- `other_side(arm, ref)`: The same point on the plate's other face.
- `width_at(arm, start, end)`: The arm's width at the axis, or a ValueError when its two faces do not share an axis.
- `PivotDrive()`: A gearbox, a chain and a plate sprocket for a pivot.
  - `.install(assembly, turning, plate, *, turn=, cam=, name=)`: Bolt the sprocket to the arm, and the gearbox to the end upright.
  - `.closer()`: The same drive with its gearbox nearer to the axis than its chain needs, for a cam to take up.
  - `.fixed()`: The same drive with its gearbox where the chain needs no cam, when the holes are good enough.
  - `.run_chain(assembly, line, plate, driver, driven, *, middle, cam, name)`: Run the chain, over a cam on `plate` when `cam` is 1 or -1: see `install`.
- `plan_pivot_drive(*, mass_kg, reach, travel_deg, seconds, motor_at, ratio=, inertia_kg_m2=, motors=, current_limit_a=, availability=)`: Choose a MAXPlanetary, a #25 chain and a sprocket, together, that swing an arm in a given time.
- `stop_block(assembly, turning, *, angle, edge, facing, on=, size=, material=, name=)`: A printed block, screwed to an upright, that the arm's plate or tube lands on at `angle`.

### `frccad.generators.rollers`

Rollers on 1/2 in hex shaft between two side plates, and a motor that drives one by belt or chain.

- `Drum(length, tube=, outside_diameter=, inside_diameter=, sleeve=, hub=)`: A plain tube roller on two hubs.
  - `.touch_diameter`: Of the surface that touches the piece: the sleeve, or the bare tube.
- `Roller`: A finished roller.
  - `.start_outboard_at`: Where the room outside the start plate begins.
  - `.touch_diameter`: The biggest diameter on the shaft, before any squeeze.
  - `.rpm_for(speed_m_s)`: Shaft speed at which the biggest wheel's surface moves at `speed_m_s`.
  - `.surface_speeds_m_s(rpm)`: One for each thing carried.
  - `.inertia()`: Of everything that turns, about the shaft, in kg-m^2.
- `roller(*, gap, carries, at=, plate=, outboard=, start_outboard=, play=, spacer_material=, name=)`: A shaft with bearings, collars, spacers and whatever it `carries`.
- `hang(assembly, roller_node, start, end)`: Put a roller between two plates, and drill the bearing holes in both.
- `RollerDrive(idler=)`: A gearbox and a belt or chain for a roller.
  - `.width`: Shaft length to leave outside the end plate: `roller(outboard=...)`.
  - `.install(assembly, roller_node, plate, *, turn=, name=)`: Bolt the gearbox to the inside face of the end plate and connect it to the roller outside it.
- `plan_drive(*, speed_rpm, torque_nm, motor_at, ratio=, kinds=, motors=, current_limit_a=, use=, idler=, availability=)`: Choose a MAXPlanetary and a belt or chain that turn a roller at a speed under a load.

### `frccad.generators.sensor_mounts`

Printed mounts for sensors, with the space each sensor looks through.

- `SensorBracket(sensor, height, turn=, adjust=, wall=, screw=)`: An L-shaped bracket.
- `sensor_bracket(sensor, *, height, turn=, adjust=, screw=, material=)`: A distance sensor, colour sensor, magnetic switch or touch sensor on an adjustable bracket.
- `BarrelMount(diameter, length, height, fit=, wall=, screw=)`: A split block that clamps one barrel sensor.
- `beam_break(*, gap, diameter, length, height, beam_width=, screw=, material=)`: Both halves of a beam break in clamps, facing each other across `gap` mm along X.
- `EncoderPlate(encoder, bolts, shaft_hole, thickness=, screw=)`: A flat printed plate that holds a Through Bore Encoder over a shaft.
  - `.outline()`: The plate's corners: round every bolt, and under the whole encoder.
- `encoder_mount(encoder, *, bolts, shaft_hole=, thickness=, screw=, material=)`: A Through Bore Encoder on a printed plate.

### `frccad.generators.shooter`

Flywheel shooters: a hood that a ball rolls along, a drive for the wheels, and the best shot to hope for.

- `HoodPath(wheel_diameter, piece_diameter, squeeze, launch_deg, feed_deg=)`: How a ball rolls round the wheels against a hood behind them.
  - `.radius`: From the wheels' axis to the side of the hood that the ball rolls on.
  - `.piece_radius`: From the axis to the middle of the squeezed ball, when wheel and hood dent it equally.
  - `.start_deg`: Where the hood's curve starts, from x towards y.
  - `.sweep`: Degrees of hood that the ball rolls along.
  - `.friction_to_draw_in`: Friction with which the wheels draw a resting ball in, even if the hood is slippery.
  - `.piece_at(angle)`: The middle of the ball when it is `angle` degrees round from x towards y.
  - `.pull_needed_n(*, piece_mass_kg, exit_speed_m_s, piece_inertia_factor=)`: Average pull of the wheels on the ball for it to stop slipping just as it leaves.
  - `.clear_beyond(diameter)`: How far from the ball's middle, along the shaft, a disc this big is out of its reach.
- `HoodJournal(stand_off, plate=, material=)`: A printed flange with a stub that the side of a hood turns on.
  - `.stub`: Diameter that the hood turns on: a sliding fit in the hole for a bearing.
- `hood_sheet(path, *, width, thickness=, lead_in=, name=)`: The sheet for a path, with as many rows of screws as it needs.
- `fit_hood(assembly, path, right, left, *, thickness=, lead_in=, wall=, name=)`: Put a curved sheet between two plates, on 1 in square tubes that are screwed to both.
- `hood_room(lane)`: How far apart the uprights of a :func:`swinging_hood` must be for a lane between its side plates.
- `lane_middle(lane)`: Where the middle of that lane is, from the `start` upright's inside face.
- `cheek_outline(path, sheet)`: The side plate of a hood that turns: straight cuts round the axis and the tubes behind the sheet.
- `swinging_hood(assembly, path, start, end, *, travel_deg, stops_at, thickness=, lead_in=, name=)`: A hood on two side plates that turn about the wheels' axis, so the squeeze is the same at every angle.
- `edge_at(outline, radius, way)`: Where an outline crosses a circle round the axis, and the direction that its edge faces there.
- `BeltDrive(motor, current_limit_a, link, motor_at, idler=)`: A motor with a pulley on its own shaft, and a belt to the wheels.
  - `.width`: Shaft length to leave outside the end plate: `roller(outboard=...)`.
  - `.power`: What it can do with no losses.
  - `.install(assembly, roller_node, plate, *, turn=, name=)`: Bolt the motor to the inside face of the end plate, and connect it to the wheels outside it.
- `declare_speed(roller_node, power)`: Tell the checks how fast the wheels could ever turn: at the motor's free speed.
- `geared_power(drive)`: The same facts about a MAXPlanetary and its belt, from :func:`frccad.generators.rollers.plan_drive`.
- `plan_belt(*, speed_rpm, motor_at, ratio=, motors=, current_limit_a=, plate=, idler=, availability=)`: Choose a motor and a belt that turn the wheels straight from the motor's shaft.
- `Forecast(wheel_rpm, top_rpm, ideal, spin_up_s, recovery_s, stored_j, whirl_rpm, pull_needed_n, unknown)`: The best shot to hope for.
  - `.speed_lost`: The share of the wheels' speed that one ball takes.
- `forecast(unit, power, *, exit_speed_m_s, piece_mass_kg, path=, piece_diameter=, wheel_diameter=)`: How fast the wheels must turn for an exit speed, and what one ball does to them.
- `whirl_rpm(unit)`: The speed at which the shaft would bow out and shake itself apart: stay well below it.

### `frccad.generators.structure`

Joints between tubes, and tubes between plates, made with commercial gussets and plugs.

- `gusset_joint(assembly, rail, cross, *, at, face=, end=, kind=, turn=)`: Butt the `end` of `cross` against a rail, and rivet a gusset over the joint on both sides.
- `brace(assembly, start, end, *, width=, height=, wall=, turn=, title=, name=)`: A tube screwed between two parallel plates, with a tapped REV plug in each end.

### `frccad.generators.winch`

A winch: rope on a drum between two plates, turned by a MAXPlanetary.

- `WoundRope(component_id=, part_number=, drum, turns, to, wound=, beyond=, color=)`: Rope on a drum, and the run from there to the load.
  - `.nominal_length`: All of the rope in mm, on the drum and off it, with nothing added for the knots.
  - `.layer`: The layer that the rope leaves from.
  - `.leaves`: Where the rope leaves the drum: the point in x and y, and the place along the drum.
  - `.run`: From the drum to the load, in x and y.
- `DrumFlange(bore=, printed=, material=, rope=)`: A printed disc that keeps the rope on the drum, with a collar over the end of the drum's tube.
- `DrumHub()`: The hub in the end of a winch's drum.
  - `.screws`: Which screws hold it in the drum.
  - `.longest_screw`: Under the head, for a screw through the drum's tube that must not reach the shaft.
- `WinchPlan(rope, rope_id, drum, gearbox, mass_kg, travel, layers, spare_turns, safety_factor, eased_a=, eased_is_tight=)`: A winch that does a job.
  - `.load_n`: The weight on the rope, standing still.
  - `.pull_at_limit_n`: The hardest that the winch pulls: the motor stalled at its current limit, on the first layer.
  - `.breaks_at_n`: Where the rope breaks with a good knot in it, on this drum.
  - `.knots`: Which knots to tie, and what the wrong one does.
  - `.wrap_deg`: How far round the drum the rope still goes with all of `travel` let out.
  - `.on_drum`: Rope on the drum with the load all the way up.
  - `.turns_at(drawn_in)`: Turns on the drum with this much of the travel wound in, when each lies close to the last.
  - `.crush_mpa`: Squeeze in the tube's wall at that hardest pull, if the hubs and the core did not help.
  - `.problems`: What a person should change or accept.
  - `.gap`: The least distance between the inside faces of the two plates.
  - `.limit_note`: What to set in the motor controller, and why.
  - `.install(assembly, *, near, far, to, beyond=, wound=, drawn_in=, turn=, name=)`: Build it between two plates that are already placed, and return the rope.
- `plan_winch(*, mass_kg, travel, seconds, rope=, layers=, spare_turns=, safety_factor=, hold_unpowered=, motors=, current_limit_a=)`: Choose a gearbox and size the drum for a load that hangs on one run of rope.

## Choosing parts

### `frccad.select.fasteners`

Choosing screws, rivets, washers and inserts for a measured stack, and listing what to buy.

- `NoFastenerError`: No listed fastener fits.
- `screw_for_nut(grip, *, thread=, head=, nut=, material=, reason=)`: The shortest listed screw that reaches two threads past the nut.
- `screw_for_thread(grip, available, *, thread=, head=, bottom=, engagement=, material=, reason=)`: The best listed screw for a tapped hole, insert or rivet nut.
- `choose_washer(thread, bearing_material)`: The washer to put between a head or nut and a part, or None when metal can take it directly.
- `choose_rivet(stack, *, diameter=, body=)`: A listed blind rivet whose grip range contains `stack`.
- `choose_rivet_nut(wall, *, thread=, material=)`: A ribbed rivet nut for a wall this thick.
- `choose_insert(thickness, *, thread=)`: The longest listed heat-set insert that fits in a printed part this thick.
- `FastenerLine(kind, thread, diameter, length, head, material, description, order_number, quantity, where=, threadlocker=)`: One kind of hardware, and where all of it goes.
- `fastener_list(assembly)`: Every screw, nut, washer, rivet, insert, ring, spacer and standoff, grouped.
- `fastener_table(lines)`: The list as plain text, ready to print and take to the hardware drawers.

### `frccad.select.gearbox`

Choosing a MAXPlanetary gearbox and motor for a job, with the reasons.

- `NoGearboxError`: Nothing REV sells does the job as described.
- `Move(inertia_kg_m2, travel_deg, seconds, load_torque_nm=)`: A load to be turned through an angle in a given time, from rest to rest.
  - `.arm(*, mass_kg, reach, travel_deg, seconds, inertia_kg_m2=)`: An arm turned directly by the gearbox, with its centre of mass `reach` mm from the pivot.
  - `.lift(*, mass_kg, drum_diameter, travel, seconds)`: A weight raised `travel` mm on a drum or sprocket turned directly by the gearbox.
- `GearboxOption(gearbox, margin, torque_margin, speed_margin, move_seconds, running_current_a, holding_current_a, weakest_part, strength_used, length, mass, reasons, warnings)`: One gearbox that does the job.
  - `.current_limit_a`: What to set in the motor controller.
  - `.limit_note`: What to set in the motor controller, and why not more.
- `Rejected(gearbox, why, detail, margin=)`: One gearbox that does not do the job.
  - `.closeness`: To sort by.
- `GearboxChoice(options, rejected, assumptions)`: Ranked options, best first, and everything that was turned down.
  - `.nearest`: The gearbox that came closest to the job, out of those that were turned down for a number.
  - `.why_not(*, stages, motor=)`: Why a particular stack was turned down, for each motor and brake position tried.
  - `.report(top=)`: The best options, the reasons, what was rejected, and what was assumed, as plain text.
- `gear_sets(gearbox)`: How many gear meshes in a row lose power.
- `team_stage_efficiency()`: The share of torque that a gear set passes on: the team's own number, or our estimate.
- `train_efficiency(gearbox, stage_efficiency)`: Efficiency of the whole gearbox from an assumed efficiency for each gear set.
- `shaft_limit(material=)`: Torque at which a 1/2 in rounded hex output shaft, tapped 10-32 at its end, twists for good.
- `jam_torque_nm(gearbox, current_limit_a)`: Torque at the output when something jams and the motor pushes at its current limit.
- `safe_motor_torque(gearbox, *, safety_factor, shaft_material=, max_output_nm=)`: The most motor torque that the gears, the shaft and what follows them can take, and which sets it.
- `candidates(motors, *, brakes=, use=)`: Every stack of one to three cartridges on each motor, in REV's order.
- `select_gearbox(*, torque_nm=, speed_rpm=, move=, use=, motors=, current_limit_a=, hold_torque_nm=, hold_unpowered=, max_output_nm=, max_length=, max_mass_kg=, same_direction=, voltage=, stage_efficiency=, safety_factor=, shaft_material=, constants=)`: Find motor and gearbox combinations for a job, best first.
- `assumed(name, fallback, *, given=, team=)`: A value passed in, else the team's own `limits` entry in `team/profile.yaml`, else the fallback.

### `frccad.select.transmission`

Choosing a belt, chain or gear pair between two shafts, from parts that are really sold.

- `Item(component_id, part_number, what, provisional=, quantity=)`: One thing to order.
- `WheelChoice(component_id, part_number, teeth, bore, pitch_diameter, status, build=, spacing_teeth=, adapter=, old_stock=)`: One pulley, sprocket or gear, and what it needs to fit the shaft.
  - `.part()`: The real part, to put in an assembly.
- `DriveOption(kind, driver, driven, ratio, center_distance, shift, new_driven, loop, loop_teeth, wraps, teeth_meshed, reverses, pull, utilisation, rating, overloaded, adjust_closer, adjust_further, diameters, width, guide=, most_torque_nm=, extras=, availability=, ranks=, problems=, notes=, same_geometry=)`: One way to connect the two shafts.
  - `.fixed_distance`: How far apart to draw the shafts when nothing can adjust the belt or chain.
  - `.fixed_at(exact)`: That distance from (0, 0), for a shaft whose exact place is given.
  - `.shopping`: Everything to order.
  - `.connect(assembly, driver, driven, name=)`: Run the belt or chain round the two wheels, or mesh the gears.
  - `.provisional`: True when any part of this comes from a source that nobody has confirmed.
- `DriveChoice(options, found, rejected)`: The answer from :func:`select_drive`: options best first, and why the others were left out.
  - `.why()`: What ruled out the most combinations, most common first.
  - `.report()`: The options as text, with everything to order and every warning.
- `select_drive(driver, driven, *, ratio, torque_nm, speed_rpm, driver_bore=, driven_bore=, kinds=, max_shift=, ratio_tolerance=, max_driver_diameter=, max_driven_diameter=, max_width=, reverses=, service_factor=, availability=, driver_ok=, driven_ok=, limit=)`: Every way to connect two shafts with parts from the catalog, best first.

### `frccad.catalog.registry`

Finding and reading catalog components.

- `CatalogError`: A catalog file is wrong.
- `Component`: One catalog entry.
  - `.value(name)`: The value with its status and source.
  - `.get(name)`: The number in internal units, or :class:`~frccad.values.MissingDataError` when unknown.
  - `.text(name)`: A non-numeric value, such as a material name.
  - `.flag(name)`: A yes-or-no value, such as `uses_can`.
  - `.table(name)`: A list or table value with its numbers in internal units, such as hole positions.
  - `.option(**match)`: The one option whose fields equal `match`, for example `option(teeth=24, width_mm=9)`.
- `catalog()`: Every component by id.
- `search(text=, *, category=, manufacturer=)`: Components containing every word of `text`, best matches first.
- `unverified(components)`: (component, value, status) for each value that does not come from the manufacturer.

### `frccad.catalog.materials`

Material properties, read from the catalog so that each one has a source.

- `material(name)`: The catalog entry for a material name such as `"6061-T6"`, or None when it is not listed.
- `density(name)`: Density in kg/m^3.

### `frccad.inventory.files`

Inventory files: CSV for students and spreadsheets, JSON for programs.

- `find_inventory(start=)`: `team/inventory.csv` in this folder or the nearest folder above it.
- `load_inventory(path=)`: Read a `.csv` or `.json` inventory.
- `team_inventory()`: The team's inventory, read again only when the file changes.
- `save_inventory(inventory, path)`: Write every row to a `.csv` or `.json` file.
- `checked(rows, where)`: Rows as an inventory.

### `frccad.inventory.model`

Inventory rows, and what they say about one part.

- `InventoryError`: An inventory file has bad rows.
- `State`: What is known about having an item.
- `Rank`: How easily the team can get enough of an item.
- `Item`: One row of the inventory.
  - `.free`: Usable pieces that are not reserved.
- `Stock(component_id, part_number, rows, exact)`: What the inventory says about one part.
  - `.counted`: Free pieces, or None when nobody has counted this very part.
  - `.at_most`: The most there can be of this part: every free piece of its family.
  - `.rank(quantity=)`: How easily the team can get this many pieces.
  - `.explain(quantity=)`: One plain sentence for a report.
- `Inventory`: Every row, with lookup by component and part number.
  - `.look_up(component_id, part_number=, *, variant=)`: What the team has of one part.
  - `.problems()`: Rows that can never match a part, counts that cannot be used, and too many reserved.
- `plain_number(part_number)`: A part number for comparing.
- `availability(component_id, part_number=, *, variant=, quantity=, inventory=)`: How easily the team can get a part.

### `frccad.inventory.sizes`

Comparing sizes that people write down, such as `10-32 x 1 in`, and the ids of raw stock.

- `facts(size)`: The separate facts in a size, so that `10-32 x 1/2 in` equals `10-32x0.5"`.
- `includes(size, written)`: Whether everything written is true of a size: `10-32` and `L2` fit `10-32 x 1 in, ratio L2`.
- `stock_key(component_id)`: An id for comparing: `stock.tube-2x1x.125-6061-t6` is the bar `stock.tube-1x2x0.125-6061-t6`.
- `stock_problem(component_id)`: Why no part can match this raw-stock id, or an empty text when it looks right.
- `variant_problem(variant, record, *, counted)`: Why no part of this catalog record can match a variant, or an empty text when it looks right.

### `frccad.inventory.sources`

Connecting an outside inventory system.

- `InventorySource`: Anything that can list what the team has.
  - `.read()`: Every row, now.
- `FileSource(path)`: The CSV or JSON file as a source: the one used today, and the example to copy.
- `inventory_from_rows(rows, name=)`: Rows of field names and values as an inventory, with every bad row reported by its number.

## Parts

### `frccad.parts.battery`

The robot battery and the printed parts that hold it.

- `Battery(component_id=, lift_out=, terminal_room=, size_tolerance=)`: A 12 V battery standing on z=0, centred, with its long side along X.
  - `.largest()`: The biggest battery the size rule allows, or this one if it is bigger.
- `PrintedPart(material=)`: A 3D-printed part that goes on the robot.
- `BatteryBox(battery=, wall=, floor=, wall_height=, clearance=, strap_width=, groove=, screw=, screw_hole=)`: A printed tray: a floor, four low walls, and a groove under the floor for the strap.
  - `.screw_points()`: The four screws, seen from above.
  - `.counterbore()`: Diameter and depth that take a button head on a large washer, below the battery.
- `BatteryStrap(battery=, width=, thickness=, below=, side=)`: A buckle strap round the battery and its tray.

### `frccad.parts.bearings`

Hex and round bore bearings and bushings, flanged or not.

- `Bearing(bore=, outside_diameter=, flanged=)`: A ball bearing, needle bearing or bushing.
  - `.housing_hole()`: The hole for the plate or tube that holds it, at the bearing's nominal outside diameter.
  - `.dynamic_load()`: Basic dynamic radial load rating in newtons.
- `half_hex_bearing(name=)`: The usual FRC bearing: 1/2 in hex bore, 1.125 in outside diameter, flanged (REV-21-1915).

### `frccad.parts.belts`

Timing belts as closed loops, built from the pulleys they run on.

- `LoopPart`: What belts and chain share: a flat closed band round a set of wheels, in its own XY plane.
  - `.nominal_length`: The length the belt or chain really has, in mm along its pitch line.
  - `.path`: The pitch line round the wheels as they are placed.
  - `.tightness`: How much longer the path is than the belt or chain, in mm.
- `band(path, inner, outer, z0, z1)`: A solid band along a loop.
- `Belt(teeth=, wheels=)`: A timing belt of a given number of `teeth`.
  - `.sold`: Whether the supplier lists this length.
  - `.profile`: `"HTD 5M"`, `"GT2 3M"` or `"RT25"`.
  - `.back`: Distance from the pitch line to the back of the belt, where an outside idler presses.
  - `.tooth_tip`: Distance from the pitch line to the tips of the teeth, where a plain inside idler presses.
- `belt_around(assembly, belt, *, teeth, on, outside=, name=, any_length=, carried_by=)`: Run a belt round pulleys that are already on their shafts, and return its node.
- `loop_wheels(assembly, on, outside, running)`: The running faces, and the wheels they make in the plane of the first one, as placed now.
- `with_names(problem, names)`: The problem, and which part each of its wheel numbers is.
- `place_loop(assembly, part, refs, name, carried_by=)`: Put the loop on its first wheel, centred on the teeth, and claim the others.

### `frccad.parts.bought`

Bought parts: anything whose numbers come from the catalog.

- `BoughtPart(component_id, part_number=)`: `part_number` picks one row of the component's options, such as one belt length.
  - `.option`: The chosen option row, or an empty dict when the component has no options.
  - `.order_number`: What to type into the supplier's shop.
  - `.dim(name)`: A catalog number in internal units.
  - `.guesses()`: Dimensions in this shape that no source gives.
  - `.model()`: The mechanical shape: right interfaces, right outside size, no needless detail.
  - `.mass()`: The catalog mass.

### `frccad.parts.chain`

Roller chain as a closed loop, built from the sprockets it runs on.

- `Chain(links, half_link=, wheels=)`: A loop of `links` pitches, counting inner and outer links.
  - `.size`: `"#25"` or `"#35"`.
  - `.closes`: Whether the ends can be joined: an even count, or an odd one with a half link.
  - `.band_width`: Width over the pins.
  - `.height`: Height of the link plates.
  - `.between_plates`: Space between the inner plates, where the sprocket teeth go.
- `roller_seat(wheel)`: The direction from a sprocket's middle to a place where a roller sits, in degrees from its X axis.
- `chain_around(assembly, chain=, *, links, on, outside=, name=, half_link=, carried_by=)`: Run a chain round sprockets that are already on their shafts, and return its node.
- `chain_wheels(assembly, plain, on, outside=)`: The faces that a chain runs on, and the wheels they make: see :func:`chain_around`.
- `ChainCam(middle, material=)`: A printed disc with its screw off-centre, for the back of a chain.
  - `.turned(way)`: Where the middle of the disc is when it is turned as far as it goes in a direction.

### `frccad.parts.collars`

Shaft collars and spacers, and the shared base for every bought part that rides on a shaft.

- `BoreSize(profile, size, standard=, corner=)`: A bore or shaft section.
  - `.envelope`: The diameter of the smallest round hole that this section passes through.
- `read_bore(text)`: Turn a catalog's bore text, such as `"1/2 in hex"` or `"8 mm keyed"`, into a size.
- `bore_texts(row_text)`: The separate choices in a catalog bore: "8 mm SplineXS or 1/2 in hex" is two.
- `same_bore(row_text, wanted)`: Whether a catalog row's bore is the one asked for, however each of them is written.
- `row_number(owner, row, name)`: A number from one option row, such as `flange_od_mm`, or from the component if the row has none.
- `CatalogRow()`: One row of a catalog component's options, chosen by part number or by what it is.
  - `.row_status`: How far the catalog trusts this row.
  - `.number(name)`: A number from this part's row, or from its component.
  - `.label`: What to call this part in a message: its number, or its family and row.
- `disc(diameter, z0, z1)`: A solid cylinder on the Z axis from `z0` to `z1`.
- `bored(body, bore, length)`: `body` with a bore cut along Z.
- `ring_faces(diameter, length)`: `start` and `end`: the flat faces at z=0 and z=length.
- `Collar()`: A clamping shaft collar.
  - `.split`: True when it can be fitted without sliding it over the end of the shaft.
- `Spacer(width=)`: A loose spacer.
- `ToothedWheel(teeth=, bore=, material=)`: What pulleys, sprockets and gears share.
  - `.count`: The number of teeth.
  - `.grips`: Whether the bore turns with its shaft.
  - `.outside_diameter`: Diameter over the teeth.
  - `.clearance_diameter`: The circle to keep clear of everything else, with the belt, chain or gear mesh in place.

### `frccad.parts.controllers`

Motor controllers, and which one can drive which motor.

- `Drive(ok, motor, controller, adapter, reason)`: Whether a controller can run a motor, and what goes between them.
- `how_to_drive(motor, controller)`: Whether `controller` runs `motor` directly, through an adapter, or not at all.
- `controllers_for(motor)`: Every controller that can run a motor.
- `measure(c, interface, value)`: A number from one of a component's catalog interfaces, in internal units.
- `tap_drill(thread)`: Tap drill for a thread such as `"10-32"` or `"M3"`, from the catalog's thread tables.
- `tapped_circle(c, name, *, evenly_spaced=)`: A motor-style ring of tapped holes, with each hole at the angle the catalog gives.
- `flat_sided_disc(diameter, flats, thickness)`: A disc from z=0 down to `-thickness`, cut to `flats` along Y.
- `drill_pattern(body, pattern, frame, fallback_depth)`: Cut a pattern's holes.
- `SparkMax(component_id=, color=)`: SPARK MAX: a box lying on z=0, with its length along X.
- `VortexBack(component_id=, color=)`: What bolts to a Vortex and carries its mounting face: a SPARK Flex or a Solo Adapter.

### `frccad.parts.curved_sheet`

Thin sheet that is cut and drilled flat, and that its screws then hold in a curve.

- `TooTightError`: The sheet would crack, at once or some weeks later.
- `tightest_curve(thickness, material=)`: The smallest radius that a sheet may be held in without heat, from a sheet supplier's guide.
- `Bend(radius, angle)`: A round stretch of a sheet: its radius on the hollow side, in mm, and the degrees it turns.
- `FlatSheet(radius)`: A curved sheet as it lies on the bench.
  - `.how_it_curves`: For a drawing of a flat sheet whose picture in the robot is curved.
- `CurvedSheet(stretches, rows, width, thickness, flat=, material=)`: A rectangle of sheet that turns one way only, as a row of `stretches`: straight lengths and bends.
  - `.radius`: Of its tightest bend, on the hollow side.
  - `.uses(stretch)`: How much flat sheet a stretch takes, at the middle of the thickness.
  - `.length`: Of the flat sheet, along the curve.
  - `.at(along)`: Where a point of the flat sheet ends up: on the hollow side, X along the sheet and Z out of it.
  - `.interfaces()`: Every face, and `edge`: the corner where the sheet starts, on its -Z edge, with X along it.
  - `.as_cut()`: The flat plate to saw and drill.
  - `.mirror_image()`: The other hand: the same sheet from its other end.

### `frccad.parts.electrical`

Control system parts: Systemcore, power distribution, radio, breaker, signal light, connectors and wire.

- `Connector(size=)`: A port wider than one wire: a plug, or a row of sockets that are drawn as one.
- `interface_value(part, interface, name)`: A number kept under one of a component's catalog interfaces, in internal units.
- `socket_size(part, interface)`: Width and height of a connector's opening, or of the whole row.
- `tie_notches(part)`: X of the cable-tie notches in the long edges of a part.
- `positions(part, interface)`: The (x, y) places, in mm, that a catalog interface describes in words.
- `bend_radius_min(gauge_awg)`: The tightest bend for a wire size, measured to the middle of the wire.
- `screw_for(hole_diameter)`: The largest common screw that passes a hole with at least 0.13 mm to spare, or None.
- `FromMakersFile`: A bought part whose detailed shape comes from the cached and repaired copy of its maker's file.
- `Device(port_room=)`: A boxed electrical part, built from its catalog length, width, height and hole pattern.
  - `.ports()`: Connectors.
  - `.ports_known`: Whether this part says where its connectors are.
  - `.mount_interface()`: The screw holes, or a plain face for a part that has none.
- `Systemcore(component_id=, plug_height=)`: The 2027 robot controller.
  - `.wire_room`: Straight wire behind a plug, plus the bend.
  - `.model()`: A slab to the lid, and a raised block between the screw corners up to the tallest connector.
- `PowerDistribution(component_id=, branch_wire_awg=)`: A power distribution device.
  - `.channels`: How many circuits it can feed: `high` (motor controllers), `low` and `switched`.
  - `.size()`: Case length, width over the terminal levers, and height with breakers fitted.
  - `.model()`: The case at its body size, and a terminal strip along each long side at the size over terminals.
- `PDH(**fields)`: REV Power Distribution Hub.
- `Radio(component_id=)`: The VH-109 robot radio.
  - `.ports()`: One port for all the sockets of an end, and then the two that a robot uses, which are in end B.
- `MainBreaker(component_id=, hand_room=)`: The 120 A main breaker.
  - `.ports()`: Where each cable leaves the breaker, in line with its stud.
- `BatteryConnector(component_id=, mated=, pull_room=)`: One half of an SB50 battery connector, mating face at +X.
- `SignalLight(component_id=, diameter=, height=, mount_hole=)`: The robot signal light.
  - `.model()`: The light on the panel, and the neck and terminals that go through its hole.
- `device(component_id, **fields)`: The part for a boxed device in the catalog, such as `device("rev.mini-power-module")`.
- `Wire(component_id=, gauge_awg=, ready_made=, path, bend_radius=, conductors=)`: A run of wire along straight lines through `path`, with a round bend at each corner.
  - `.diameter`: Over the insulation, using the thicker listed wire.
  - `.smallest_bend`: The tightest bend that the catalog allows, to the middle of the wire.
  - `.turning_points()`: The path without the points that lie on a straight run, such as a clip or a grommet.
  - `.corners()`: Each corner: where it is, the turn in degrees, and the largest radius its straight parts allow.
  - `.tightest_bend()`: The sharpest corner as it will really be bent: (where, radius).
  - `.length()`: Length along the middle of the wire, with rounded corners.

### `frccad.parts.elevator`

Parts of an elevator: bearing blocks between its stages, and what joins a chain to a stage.

- `ElevatorBlock(component_id=, part_number=)`: REV clamping elevator bearing block, as its maker's CAD file lies.
  - `.gap()`: Between the tubes of two neighbouring stages.
  - `.reach`: How far the block stands out from the tube's 1 in face.
  - `.half_length`: From its middle to either end, along the tube.
- `StopPuck(length=, diameter=, material=)`: A slice of 1 in aluminum bar for a hard stop.
- `LiftChain(pieces=)`: A chain whose straight runs are places for a tab.
  - `.cut_to`: Every piece, in links and from the middle of its first hole to the middle of its last.
  - `.length()`: How much chain it takes, all pieces together.
- `ChainTab(thickness=, pitches=, material=)`: A 1/8 in plate that both ends of a chain are pinned to, `pitches` apart along its Y axis.
  - `.span`: From pin to pin.
  - `.edge`: From a pin to the plate's edge: all the room there is before the next link of the chain.
  - `.screws_at`: How far the plate's screws are to the side of the chain.
  - `.screws`: Where the two screws are along Y.
  - `.strength_n()`: The pull at which a pin tears out of the plate or crushes its hole.
- `ConnectingLink(component_id=, part_number=)`: A #25 connecting link: one pin on the Z axis, the other one pitch along +X, both centred on z=0.
- `Turnbuckle(component_id=)`: REV's #25 chain turnbuckle at the middle of its adjustment, lying along Z between its two pins.
  - `.span`: From pin to pin as drawn: the middle of what it can be set to.
  - `.adjust`: How far it can be set either way from there.

### `frccad.parts.fasteners`

Screws, nuts, washers, rivets, rivet nuts, tee nuts, heat-set inserts and retaining rings.

- `row_value(row, owner, *names)`: The first of `names` present in a catalog option row, in internal units.
- `Thread(name, major, pitch, pitch_diameter, stress_area, tap_drill=, close=, free=)`: One screw thread.
  - `.hole(fit=, depth=)`: The hole to drill for this screw.
- `thread(name)`: Look up a thread: `thread("10-32")`, `thread("1/4-20")` or `thread("M5")`.
- `all_threads()`: Every thread in the catalog.
- `UnlistedLengthError`: A screw length no listed supplier makes.
- `Screw(component_id=, thread=, length, head=, material=, threadlocker=, reason=)`: A machine screw.
  - `.lengths(thread_name, head=, material=)`: Lengths a maker lists, in mm, shortest first.
  - `.length_is_listed`: False when no source says this length can be bought.
  - `.row`: Strength and torque values for this screw.
  - `.head_diameter`: The widest part of the head.
  - `.bearing_diameter`: The width that rests on the part whichever way the head is turned.
  - `.key_size`: Hex key across flats, or the wrench size of a hex head.
  - `.thread_start`: Where the full thread begins, below the head.
  - `.shank_end`: How far below the head a plain shank as thick as the thread reaches.
  - `.tip`: Distance from the `mount` face to the end of the thread.
- `screw_family(thread_name, head=, material=)`: The catalog component that lists a kind of screw.
- `ShoulderScrew(component_id=, shoulder=, length, maker=, threadlocker=, reason=)`: A screw with a ground shoulder that parts can turn on.
  - `.shank_diameter`: The shoulder.
- `Nut(component_id=, thread=, style=)`: A hex nut resting on z=0.
  - `.across_flats`: Wrench size.
  - `.widest`: The diameter that must fit past everything when the nut goes on.
  - `.bearing_diameter`: The diameter that presses on the part.
- `Washer(component_id=, thread=, style=)`: A flat washer resting on z=0.
- `BlindRivet(component_id=, part_number=, stack)`: A set (already pulled) blind rivet holding `stack` mm of material.
  - `.grip`: Thinnest and thickest stack this rivet is made for.
  - `.tail_length`: How far the formed end stands out behind the stack.
  - `.shear_strength`: Ultimate shear of one rivet, in newtons.
  - `.mass()`: Shank, head and formed end.
- `RivetNut(component_id=, part_number=, stack)`: A threaded rivet set in a wall `stack` mm thick.
  - `.hole`: What to drill in the wall.
  - `.length`: From under the flange to the inner end, once set.
- `HeatSetInsert(component_id=, thread=, length)`: A brass insert melted flush into a printed part.
  - `.hole`: The printed hole, two thread pitches deeper than the insert so melted plastic has room.
  - `.boss_diameter`: The smallest printed boss that should hold it.
- `insert_lengths(thread_name)`: (catalog component, listed lengths) of straight heat-set inserts for a thread.
- `RetainingRing(component_id=, shaft_diameter)`: An external snap ring in its groove, from z=0 up to its thickness.
  - `.clearance_diameter`: The room the ring needs once it has snapped into the groove.
  - `.fitting_diameter`: The room it needs while the pliers hold it open.
  - `.thrust_load`: The maker's groove rating in newtons, for a round steel shaft.
  - `.groove(at)`: The groove to turn, with its near edge `at` mm from the shaft's start.
- `hex_key_reach(key_size)`: The longest short arm of a standard hex key, in mm, or None when the catalog does not list it.
- `TeeNut(component_id=, part_number=)`: A tee nut pressed into wood.
  - `.for_board(thickness)`: The longest one that leaves 1/8 in of wood in front of its barrel.
  - `.barrel`: Length of thread, from the wood's surface inwards.
  - `.hole`: What to drill through the wood.
  - `.mass()`: From its drawn shape, without the four small prongs.

### `frccad.parts.gears`

Spur gears and motor pinions, and :func:`mesh_gears` to declare that two of them run together.

- `Gear(spacing_teeth=)`: A spur gear or pinion.
  - `.diametral_pitch`: Teeth per inch of pitch diameter.
  - `.spacing`: The tooth count to use for centre distance.
  - `.pitch_diameter`: The circle that touches the mating gear's.
  - `.outside_diameter`: Over the teeth.
  - `.clearance_diameter`: The pocket to leave for it: outside diameter plus 1 mm all round (our estimate).
  - `.length`: How much shaft it takes up.
- `mesh_gears(assembly, first, second, *, angle=, extra=)`: Declare that two gears run together, so their overlap is expected and their distance is checked.

### `frccad.parts.gussets`

Commercial gussets and tube plugs, with the hole patterns of the real parts.

- `Gusset(component_id=, kind=)`: A flat REV bracket, chosen by `kind` ("90deg", "T-Shape", ...) or by `part_number`.
  - `.kinds()`: The shapes that can be used: those with recorded hole positions.
  - `.holes`: Hole centres in gusset coordinates, in the maker's order.
- `TubePlug(component_id=, part_number=)`: A REV MAXTube endcap: an aluminium plug that gives a tube end tapped 10-32 holes.
  - `.for_tube(tube)`: The plug for a tube with `width`, `height` and `wall` in mm, such as a `RectTube`.
  - `.section`: (narrow, wide) outside size, in mm.
  - `.depth`: How far it goes into the tube.
  - `.pocket_width`: Width of the hollow inside, which the side holes break into.
  - `.end_wall`: Metal behind the holes in the outer face: the longest thread a screw can use there.
  - `.side_wall`: Metal behind the holes in the four sides.

### `frccad.parts.motors`

REV motors with their real mounting holes and shafts.

- `spline_diameter(text)`: Outside diameter of an external 30 degree spline from its description: module x (teeth + 1), ISO 4156.
- `Motor(current_limit_a=, shaft_cut_to=, color=)`: A NEO V1.1, NEO 2.0 or NEO 550.
- `VortexMotor(component_id=, current_limit_a=, color=)`: The Vortex by itself, which has **no mounting face**: its only front interface is `dock`.
  - `.body_length`: What shows behind the controller: docked length less the controller's thickness.
- `vortex_shafts()`: Shafts REV sells for the Vortex: the name to pass as `shaft=`, and the catalog id.
- `VortexShaft(color=)`: A shaft for the Vortex, seated in the motor.
- `motor(which, *, current_limit_a=, shaft=, controller=)`: A motor ready to bolt on, with `mount` and `output` interfaces.
- `mass_of(item)`: Total mass of a motor or any assembly.

### `frccad.parts.planetary`

REV MAXPlanetary: describe a gearbox, find out what is wrong with it, and get its geometry.

- `Rating`: What REV's allowed-stack chart says about a motor and a set of cartridges.
- `Problem(severity, message, fix=, about=)`: Something wrong, or not known, about a gearbox.
- `Screw(size, quantity, purpose, supplied, length=)`: A screw needed to build the gearbox.
  - `.to_buy()`: One of these screws as a part, for the parts list.
- `StageLoad(name, torque_nm, breaks_at_nm, limit_nm, note=)`: Torque on one element, compared with what it can take.
  - `.utilisation`: 1.0 is exactly at the limit.
- `ratios_sold()`: The cartridge ratios REV sells, smallest first.
- `best_order(*ratios)`: Cartridges in REV's order, motor side first: any 2:1, then the highest ratio down to the lowest.
- `MaxPlanetary(motor, stages, brake=, output_shaft=, current_limit_a=, use=, load_torque_nm=, universal_input=, motor_turn=, controller=, motor_shaft_cut_to=, vortex_spacer=)`: One MAXPlanetary gearbox with its motor.
  - `.ratio`: Motor turns for each output turn.
  - `.turns_same_way`: False when the output turns opposite to the motor, seen from one side.
  - `.stack`: Everything between the input and output stages, motor side first, with `"brake"` in its place.
  - `.cartridges`: Cartridges in the stack, counting the brake.
  - `.input_stage`: Catalog id of the input stage that holds the motor.
  - `.input_kits`: Kits to buy as well as the base kit.
  - `.input_length`: How much length the input stage adds.
  - `.spacer`: Thickness of the plate between motor and input stage: a NEO 550 has one, and some Vortexes do.
  - `.length`: From the motor's face to the output face, without the shaft.
  - `.overall_length`: From the back of the motor to the output face, without the shaft.
  - `.mass(*, with_motor=)`: Mass as built.
  - `.screws()`: Every screw needed to assemble it.
  - `.build_notes()`: What the person assembling it must know, in order.
  - `.rating()`: REV's chart entry for this stack and motor, and the reason in words.
  - `.problems()`: Everything wrong with the choice of parts.
  - `.loads(motor_torque_nm, *, safety_factor)`: Torque at each element when the motor gives `motor_torque_nm`, taking no credit for friction.
  - `.motor_torque_limit(*, safety_factor)`: The most motor torque that keeps every element within its limit.
  - `.ratio_after_brake`: Reduction between the brake and the output.
  - `.brake_torque(load_torque_nm)`: What the brake feels when the load turns the output with this torque.
  - `.holding_limit(*, safety_factor)`: The most load torque the brake and gears hold with the power off: 0 without a brake.
  - `.release_torque(load_torque_nm)`: Motor torque needed to unlock the brake under this load, even to let it down.
  - `.face_points`: The four 10-32 face holes at (x, y), **looking at the output face** with the ears left and right.
  - `.motor_turns()`: The angles at which the motor's holes meet the input stage's, nearest to zero first.
  - `.assembly(name=)`: The whole gearbox with its motor, as parts you can place, check and order.
- `PlanetaryBase(component_id=, cartridges, stage, length, motor=, color=)`: The base kit as built: the output stage, and the V1 input stage when the gearbox uses it.
- `PlanetaryInput(stage, length, spacer=, motor_turn=, color=)`: A separately bought input stage.
- `PlanetaryCartridge(component_id=, color=)`: One cartridge, from z=0 down to the next one.
- `PlanetaryShaft(component_id=, color=)`: A REV rounded hex shaft in the output socket.
- `Neo550Spacer(component_id=, color=)`: The plate between a NEO 550 and the input stage, from the 550 kit.
- `BoughtScrew(component_id=, thread=, length, head=, material=)`: A 10-32 socket head screw that builds the gearbox and that no REV kit includes.
- `PlanetaryGearbox`: A built MAXPlanetary.

### `frccad.parts.pulleys`

Timing belt pulleys: HTD 5M, GT2 3M and REV's RT25.

- `belt_profile(owner)`: The tooth shape of a belt or pulley: `"HTD 5M"`, `"GT2 3M"` or `"RT25"`.
- `profile_number(owner, name)`: A dimension of a belt shape, such as `pitch_line_offset`, from the part or its Gates table.
- `Pulley(belt_width=)`: A timing pulley.
  - `.profile`: The belt it takes: `"HTD 5M"`, `"GT2 3M"` or `"RT25"`.
  - `.length`: How much shaft it takes up.
  - `.groove`: Space between the flanges.
- `takes_belt(row, width)`: Whether a row takes a belt this wide.

### `frccad.parts.rollers`

Roller tube, hubs for its ends, and silicone sleeve for grip.

- `TubeSize(stock_id, outside_diameter, inside_diameter, material)`: One size of roller tube on sale.
- `find_tubes(*, outside_diameter=, inside_diameter=, material=)`: Round roller tube that suppliers list, narrowed by whatever you give.
- `RollerTube(length, stock_id, outside_diameter=, inside_diameter=, material=)`: Round tube cut to length.
  - `.mass_properties()`: From the supplier's weight for a full length when there is one, otherwise from density.
  - `.inertia()`: About the axis, in kg-m^2.
- `TubeSpacer(stock_id=, outside_diameter=, inside_diameter=)`: A spacer for 1/2 in hex shaft, sawn from 3/4 in roller tube.
- `RollerHub(component_id=)`: Thrifty Bot's live-axle hub: plugs into 1-1/8 in ID tube and is driven by 1/2 in hex.
  - `.held_by`: What holds it in the tube, for the tag that says so.
  - `.fitting`: How the student puts it in the tube.
  - `.length`: How much shaft it takes up.
  - `.mass()`: Estimated from the shape and the density of 6061.
  - `.inertia()`: About the axis, in kg-m^2, with the mass spread evenly from bore to plug.
- `SiliconeSleeve(over, length, material=)`: Silicone tube stretched over a roller for grip.
  - `.free_inside`: Inside diameter as sold: the biggest one that is still smaller than the roller.
  - `.stretch`: How much bigger round it becomes: 0.11 means 11 %.
  - `.wall`: Estimated wall as installed.
  - `.cut_length`: Estimated length to cut, before stretching.
  - `.outside_diameter`: The diameter that touches the game piece, before any squeeze.

### `frccad.parts.sensors`

Sensors: encoders, limit switches, distance sensors and beam breaks.

- `ThroughBoreEncoder(component_id=, version=, port_room=)`: REV Through Bore Encoder on a 1/2 in hex shaft.
  - `.ear_angle`: Direction of the ear line, in degrees from the connector end, seen from the lid.
  - `.connector_end`: How far the connector end is from the shaft axis.
  - `.body_width`: Width of the body, without the ears.
- `CANcoder(component_id=, included_in=)`: CTRE CANcoder: an absolute encoder that reads a magnet on the axis under it, through z=0.
  - `.ports()`: Its wires are soldered on.
- `LimitSwitch(component_id=)`: REV Magnetic Limit Switch (`rev.magnetic-limit-switch`) or Touch Sensor (`rev.touch-sensor`).
- `RangeSensor(sees=, beam_width=)`: A distance or colour sensor that looks out of its lid, along +Z.
- `BeamBreakHalf(component_id=, diameter=, length=, beam=, beam_width=, port_room=)`: One half of a beam break: a round barrel along +Z whose lens is at z=0, looking along +Z.

### `frccad.parts.spacers`

Spacers, standoffs and crush supports for bolted joints.

- `Spacer(component_id=, length, material=, outside_diameter=)`: A stocked round spacer for a #10 screw, standing on z=0 along +Z.
  - `.lengths(material=, outside_diameter=)`: Listed lengths in mm, shortest first.
- `TurnedSpacer(length, bore, outside_diameter=, printed=)`: A round spacer made to any length: turned on the lathe, or printed with `printed=True`.
  - `.print_frame()`: A printed one stands on its end, so that the layers are pressed together.
- `spacer(length, thread_name=)`: An aluminium spacer of exactly this length: a stocked one when it exists, else one to turn.
- `Standoff(component_id=, length)`: A hex standoff, drilled through and tapped 10-32 at both ends, standing on z=0 along +Z.
  - `.thread_depth`: Depth of thread in each end.
- `CrushBlock(length, width, height, material=)`: A printed block that fills a tube so a bolt cannot crush it.
  - `.inside(tube, *, length, clearance=, **more)`: A block that slides into `tube`.
- `printed_slip()`: Total clearance for a printed part that must slide over or into another, from the team profile.

### `frccad.parts.sprockets`

Sprockets for #25 and #35 roller chain.

- `chain_size(pitch)`: `"#25"` or `"#35"` for a pitch in mm.
- `chain_standard(size)`: The catalog's ANSI chain for `"#25"` or `"#35"`.
- `Sprocket(chain=)`: A sprocket.
  - `.size`: `"#25"` or `"#35"`.
  - `.outside_diameter`: Over the teeth.
  - `.clearance_diameter`: Room for the sprocket with chain on it: pitch diameter + pitch, or the teeth if larger.
  - `.rows`: Two for the double sprockets that run a chain each way inside a tube.
  - `.is_plate`: A flat plate that bolts to an arm or a hub, rather than a sprocket with its own hub.
  - `.length`: How much shaft it takes up.

### `frccad.parts.stock`

Raw stock the team cuts and drills: rectangular tube, flat plate and hex shaft.

- `drill_all(body, faces, holes, depths)`: Cut every hole in one operation.
- `RectTube(length, width=, height=, wall=, corner_radius=, start_cut=, end_cut=)`: Rectangular or square tube lying along +X, centred on the X axis.
- `Plate(thickness, size=, outline=, corner_radius=, cutouts=)`: Flat plate in the XY plane, from z=0 up to `thickness`.
- `TurnedEnd(diameter, length)`: A shaft end turned down to a round `diameter` for `length`.
- `TappedEnd(thread, diameter, depth)`: A threaded hole in the end of a shaft.
- `Groove(at, width, diameter)`: A retaining-ring groove, with its near edge `at` from the start end.
- `HexShaft(length, across_flats=, corner_diameter=, material=, start_turn=, end_turn=, start_tap=, end_tap=, grooves=)`: Hex shaft along +Z from the origin, with two flats facing +X and -X.
  - `.faces()`: The six flats, numbered counter-clockwise from +X, with X along the shaft.
  - `.interfaces()`: `axis` is the hex part, measured from the start end.
- `cut_ends(end, angle, face=)`: A mitered end, for `RectTube(start_cut=...)` or `end_cut=...`.

### `frccad.parts.swerve`

The SDS MK4i swerve module with NEO V1.1 or NEO Vortex motors.

- `DriveRatio(name, stages, adapter=)`: One published gearing.
  - `.ratio`: Motor turns for one turn of the wheel.
- `drive_ratios()`: Every gearing SDS sells for the MK4i.
- `steering_ratio()`: Motor turns for one turn of the wheel fork: a 14:50 gear pair, then the belt.
- `free_speed(ratio, motor_rpm)`: No-load ground speed in m/s with a new wheel.
- `UnsupportedBuildError`: These parts are not documented to work together.
- `support(drive_motor, steer_motor=)`: How well a motor choice is supported in an MK4i, and why.
- `clockings(motor_holes, needed)`: Every way to turn a motor so that each needed hole meets a tapped one.
- `MK4iBody(component_id=, ratio=, drive_motor=, steer_motor=, wheel=, rail_start=)`: Everything in the module that does not steer: three plates, spacers, gears and the encoder guard.
  - `.corner`: The outer frame corner is at (corner, corner).
  - `.motor_face(role)`: Height of the motor's mounting face above the floor.
  - `.on_adapter(role)`: Whether this motor sits on the 16T kit's adapter plate.
  - `.motor_holes(role)`: Directions of the motor screws from the motor's axis, in part coordinates.
  - `.wire_exit(role)`: The directions SDS allows for this motor's wires, as (from, to) counter-clockwise.
  - `.mass()`: The published module mass less its two NEO motors.
- `belt_teeth(module)`: (large, small) pulley of the steering belt.
- `belt_centres(module)`: Centre distance of the steering belt, from its length and its two pulleys.
- `pulley_height(module)`: Room above the main plate for the steering belt: its width and 3 mm.
- `frame_screw()`: The screw SDS sends for clamping a module to its tubes, six per module.
- `frame_hole()`: The clearance hole for the module's 10-32 frame screws.
- `MK4iWheel(wheel=)`: The wheel, its fork and the big steering pulley: everything that steers.
- `mk4i(*, ratio, motor, steer_motor=, wheel=, heading=, current_limit_a=, steer_current_limit_a=, rail_start=, allow_undocumented=)`: One module with its motors, wheel and CANcoder.
- `motor_turn(body, role, motor)`: How far to turn a motor so that its holes line up and its wires leave away from the wheel.
- `build_notes(motor, steer, gearing, level, why)`: What the person building the module must know, from the catalog.

### `frccad.parts.wheels`

Bought wheels and flywheels: compliant, grip, traction, omni, Colson, flap, cone, solid and metal.

- `option_value(owner, row, name)`: A number from one option row written as `{value, unit, status, source}`.
- `Wheel(size=, durometer=, bore=, width=)`: One wheel.
  - `.kind`: `compliant`, `grip`, `traction`, `omni`, `colson`, `flywheel` and so on.
  - `.diameter`: Outside diameter, unloaded; the bigger end of a cone.
  - `.length`: How much shaft it takes up.
  - `.bore_size`: The bore as installed.
  - `.inertia()`: About the axis, in kg-m^2.
  - `.max_speed()`: The maker's speed limit in rpm.
  - `.stiffness()`: Force for each mm of squeeze.
- `WheelHub(component_id=)`: Puts a MAXSpline wheel on 1/2 in hex shaft.
  - `.sizes()`: Width in mm of every hub, by part number.
  - `.length`: How much shaft it takes up.
  - `.inertia()`: About the axis, in kg-m^2, with the mass spread evenly from bore to spline.
- `find_wheels(*, kind=, diameter=, bore=, durometer=)`: Every catalog wheel that fits what you ask for, best-known data first.

## Calculations

### `frccad.calc.arm`

Arms and pivots: holding torque, spring assistance, swing time and hitting a stop.

- `Spring`: Anything in :mod:`frccad.calc.springs`: `force_at(length)` pulls its ends together when positive.
- `ArmMass(mass_kg, x, z=, own_inertia_kg_m2=)`: A mass at (x, z) from the pivot.
- `Assist(spring, anchor, hook, wrapped=)`: A spring from `anchor`, fixed on the robot, to `hook`, which moves with the arm.
  - `.line(angle)`: (length of the spring, lever arm in mm) with the arm at `angle`.
- `stop_force_n(energy_j, *, stop_distance)`: Peak force on a springy stop that gives by `stop_distance` mm: twice the average, 2 E / d.

### `frccad.calc.beams`

Section properties, material strength and beam bending.

- `known(value, what)`: The plain number, or `MissingDataError` naming `what` when it is unknown.
- `derived(value, note, *inputs)`: A calculated result, no more trustworthy than its weakest sourced input.
- `missing(*inputs)`: The first unknown input, or None when everything is known.
- `Strength(name, modulus, yield_strength, shear_modulus)`: What bending and twisting need to know about a material.
  - `.of(name)`: Read a material such as `"6061-T6"` or `"polycarbonate"` from the catalog.
- `Section(name, area, i_height, i_width, c_height, c_width, j, torsion_modulus)`: A cross-section, in mm.
- `rect_tube(*, width, height, wall)`: Rectangular tube with sharp corners.
- `flat_bar(*, width, height)`: Solid rectangle, such as a plate on edge.
- `round_bar(diameter, *, bore=)`: Round bar, or round tube when `bore` is given.
- `hex_bar(across_flats, *, corner_diameter=, bore=)`: Hex bar.
- `net_section(gross, loops, removed)`: `gross` less the polygons `removed`, as drilling across a shaft does.
- `PointLoad(at, newtons)`: `newtons` pushing across the beam, `at` mm from its start.
- `SpreadLoad(start, end, newtons)`: `newtons` in total, spread evenly from `start` to `end`.
- `bend(section, *, length, material, loads, supports=, fixed_at=, along=)`: Bend a straight beam.
- `safety_factor(yield_strength, stress)`: Yield over stress.
- `Line(z, deflection, slope, moment, supports, reactions)`: One plane of bending at many points along a beam.
- `solve_line(length, stiffness, supports, loads, clamp=)`: Euler-Bernoulli beam solved with cubic elements, which are exact between loads.

### `frccad.calc.bearings`

Rolling bearing life, static load and speed.

- `Rating(name, dynamic_n, static_n, max_speed_rpm)`: A bearing's published limits.
- `life_hours(*, radial_n, dynamic_rating_n, speed_rpm)`: Hours that 90 % of ball bearings survive: L10 = (C / P)^3 million turns (ISO 281, NSK).
- `static_margin(*, radial_n, static_rating_n)`: Static rating over load.
- `overhung_loads(newtons, *, overhang, spacing)`: (near, far) bearing loads from a force `overhang` mm outside a pair `spacing` mm apart.
- `moment_loads(moment_nm, *, spacing)`: The equal and opposite force on each of two bearings that resist a tipping moment.

### `frccad.calc.elevator`

Elevator lifting force, holding current and travel time, for cascade and continuous rigging.

- `Stage(mass_kg, travel, spring_n=)`: One moving stage.
- `Phase(moves, carriage_travel, carriage_per_rope, rope_force_n, rope_mass_kg, slack_braking_m_s2)`: One part of the travel.
- `Elevator(stages, rigging, drum_diameter, pulls_down=)`: `drum_diameter` is where the rope, belt or chain pulls: barrel plus rope, or a pitch diameter.
  - `.travel`: Full carriage travel in mm.
  - `.rope_travel`: How much rope the drum takes in from bottom to top.
  - `.phases()`: What the drum feels, in the order that the stages move going up.
  - `.cascade_rope_loads_n()`: Steady tension in each stage's own lifting rope.
- `Lift(hold_amps_each, drum_torque_nm, stall_rope_force_n, force_margin, accel_m_s2, top_speed_m_s, notes=)`: How a drive copes with an elevator, at the heaviest phase of the travel.
- `lift(elevator, drive)`: Holding current, spare force and top speed.
- `travel_time(elevator, drive, *, top_speed_m_s=)`: The shortest time from the bottom to a stop at the top, at the current limit throughout.
- `trapezoid_seconds(*, distance, top_speed_m_s, accel_m_s2)`: Time for a move of `distance` mm that speeds up and slows down at the same rate.
- `fastest(distance, speed_up, slow_down, top_speed=, steps=)`: (shortest time, highest speed) to cover `distance`, starting and ending at rest.

### `frccad.calc.fasteners`

Bolted and riveted joints: engagement, pull-out, torque, preload, shear, bearing, edges and groups.

- `find_material(name)`: A catalog material by the short names designs use, such as "6061-T6" or "polycarbonate".
- `material_kind(name)`: What a material is, from its name or its catalog entry, or None when neither tells.
- `is_polycarbonate(name)`: True for polycarbonate sheet and for filaments that contain it.
- `is_plastic(name)`: True for sheet plastics and printed parts, which crack, creep and need wide washers.
- `ultimate_tensile(name)`: Ultimate tensile strength in MPa, a specified minimum when one exists.
- `ultimate_shear(name)`: Ultimate shear strength in MPa: published, or 0.6 of tensile strength.
- `threads_engaged(thread_name, engagement)`: How many full threads fit in `engagement` mm.
- `pull_out(thread_name, engagement, material)`: Load in newtons that strips a tapped hole: `P = pi d_m F_s L / 3`.
- `engagement_for(thread_name, material, load)`: The engagement in mm at which `pull_out` equals `load`.
- `screw_tension(screw)`: Ultimate tension of the screw itself, in newtons, from the maker's table.
- `screw_shear(screw, *, threads_in_shear=)`: Ultimate single shear in newtons.
- `seating_torque(screw)`: The maker's tightening torque in N-m.
- `TorqueGuide(torque, preload, low, high, limited_by, method, status)`: How hard to tighten a screw, and the wide band of clamp force that gives.
- `torque_guide(screw, *, engagement=, into=, under_head=, hole=, method=)`: A tightening torque that should not break anything, with the clamp force it may give.
- `edge_limits(material)`: (minimum, wanted) distance from hole centre to edge, in fastener diameters.
- `bearing_strength(diameter, thickness, material, edge=)`: Load in newtons at which a fastener tears or crushes its hole.
- `Layer(material, thickness, edge=)`: One clamped part.
- `Capacity(shear, tension, shear_fails, tension_fails, status, notes=)`: Ultimate loads for **one** fastener, in newtons, and what fails first.
  - `.margin(shear=, tension=)`: Load factor to failure under both loads together.
- `screw_joint(screw, layers, *, engagement=, into=)`: Ultimate shear and tension of one screw.
- `rivet_joint(rivet, layers)`: Ultimate shear and tension of one set blind rivet, from the maker's table and the layers.
- `group_shear(points, force, at, moment_nm=)`: Shear on each fastener of a pattern, in newtons, when a force acts away from its middle.

### `frccad.calc.flywheel`

Flywheels and anything else that spins: inertia, energy, spin-up and recovery.

- `Drive(motor, ratio, efficiency, current_limit_a, rotor_inertia_kg_m2=)`: Motors turning a mechanism through a reduction.
  - `.torque_nm(output_rpm=)`: The most torque available at the output while it turns at `output_rpm`.
  - `.amps_each(output_torque_nm)`: Current in each motor to give a torque at the output, with friction working against the motor.
  - `.top_rpm(load_torque_nm=)`: The steady output speed where the motors just balance a load.
  - `.spin_up(*, inertia_kg_m2, to_rpm, from_rpm=, load_torque_nm=)`: Time for a load to speed up, pushing at the current limit.
  - `.rotor_at_output()`: (the rotors' inertia as felt at the output, notes).
- `ring_inertia(*, mass_kg, outer_diameter, inner_diameter=)`: A uniform disc, tube or ring about its own axis: m (R^2 + r^2) / 2, in kg-m^2.
- `inertia_of(part)`: A part's inertia about its own `axis` or `bore`, in kg-m^2.
- `total_inertia(inertias)`: The sum for everything on one shaft.
- `reflected_inertia(inertia_kg_m2, *, speed_ratio)`: Inertia as felt at another shaft: J x ratio^2, where ratio is this part's speed over that shaft's.
- `energy_j(*, inertia_kg_m2, rpm)`: Energy stored in a spinning mass: J w^2 / 2.
- `rpm_after_energy(*, inertia_kg_m2, rpm, energy_j)`: Speed after giving away some energy.
- `rim_speed_m_s(*, diameter, rpm)`: Speed of the outside surface.
- `spin_stress_mpa(*, diameter, rpm, density_kg_m3)`: Upper bound on the stress that spinning puts in a wheel made of one material: density x rim speed^2.
- `SpinDuty(shaft, speed_rpm, tested_rpm=, flywheel=)`: How fast a shaft with wheels turns, declared so that validation can check wheel speed limits

### `frccad.calc.loads`

What a mechanism carries that is not drawn as a part of it: a game piece in a claw, or a robot on a hook.

- `Carries(at, mass_kg, what, planned=)`: A mass at a point that moves with a part.

### `frccad.calc.motors`

What a motor can do: torque, current, speed and power, and how fast it moves a load.

- `OverloadError`: More was asked of the motor than it can give.
- `MixedConstantsError`: Curves built from different constant sets were compared.
- `MotorCurve(motor, constants, free_speed_rpm, free_current_a, stall_torque_nm, stall_current_a, voltage=, count=, status=, note=)`: One or more identical motors sharing a load, as the usual straight-line DC motor model.
  - `.from_catalog(motor, *, count=, voltage=, constants=)`: The curve of a catalog motor such as `"rev.neo-vortex"`.
  - `.torque_per_amp`: N-m for each amp above free current, for one motor.
  - `.top_speed_rpm`: No-load speed at this curve's voltage.
  - `.draw_at(speed_rpm, current_limit_a=)`: Amps in each motor when it pushes as hard as it can at this speed.
  - `.torque_at(speed_rpm, current_limit_a=)`: The most torque all motors together give at this speed.
  - `.current_at(torque_nm)`: Amps in **each** motor while all motors together give `torque_nm`, at any speed.
  - `.speed_at(torque_nm, current_limit_a=)`: The fastest the motors turn while giving `torque_nm` in total.
  - `.corner_speed_rpm(current_limit_a)`: Up to this speed the current limit holds torque level; above it the voltage is what runs out.
  - `.power_at(speed_rpm, current_limit_a=)`: Most mechanical watts from all motors at this speed.
  - `.peak_power(current_limit_a=)`: Most mechanical watts at any speed.
  - `.efficiency_at(speed_rpm, current_limit_a=)`: Mechanical watts out over electrical watts in, when pushing as hard as possible at this speed.
  - `.battery_current_at(torque_nm, speed_rpm)`: Amps from the battery for **all** motors at one operating point, with the controller lossless.
  - `.changed(*, count=, voltage=)`: The same motor with another count or voltage.
  - `.describe()`: One line saying which numbers this is, for reports.
- `require_same_constants(*curves)`: The constant set shared by all curves.
- `suggested_current_limit(motor)`: REV's suggested smart current limit for one motor, as (lowest, highest) amps.
- `stall_tests(motor)`: Seconds a stopped motor lasted in REV's tests, by current in amps.
- `stall_time(motor, current_a)`: Seconds a stopped motor lasted in REV's test at this current, or at the next higher one tested.
- `Motion(seconds, peak_speed_rpm, notes=)`: How long a move takes.
- `time_to_speed(curve, *, inertia_kg_m2, ratio, speed_rpm, efficiency, load_torque_nm=, current_limit_a=, start_rpm=, rotor_inertia_kg_m2=)`: Time to bring a load to `speed_rpm` with the motors pushing as hard as they can.
- `time_to_move(curve, *, inertia_kg_m2, ratio, travel_deg, efficiency, load_torque_nm=, current_limit_a=, rotor_inertia_kg_m2=)`: Shortest time to turn a load through `travel_deg`, starting and ending at rest.

### `frccad.calc.rollers`

Rollers and game pieces: surface speed, squeeze, spacing and theoretical shot speed.

- `surface_speed_m_s(*, diameter, rpm)`: Speed of a roller's surface.
- `piece_speed_m_s(surface_1_m_s, surface_2_m_s=)`: Speed of a piece gripped between two surfaces: the mean of the two.
- `piece_spin_rpm(surface_1_m_s, surface_2_m_s, *, piece_diameter)`: Spin of a round piece between surfaces at different speeds.
- `centre_distance(*, piece, squeeze, diameters)`: Distance between the axes of two opposed rollers that squeeze a piece by `squeeze` in total.
- `axis_height(*, piece, squeeze, diameter)`: Height of a roller's axis above the floor, plate or hood that the piece is pressed against.
- `squeeze(*, piece, centre_distance, diameters)`: How much two rollers squeeze a piece.
- `bite_angle_deg(*, piece, squeeze, diameter, opposed=)`: How far round the roller, before the tightest point, a round piece first touches it.
- `contact_length(*, piece, indent, diameter)`: Straight-line length of the patch where a round piece and a roller overlap by `indent`.
- `rollers_touching(*, piece_length, pitch)`: The fewest rollers in a row that a piece rests on, whatever its position.
- `TheoreticalShot(theoretical_exit_speed_m_s, theoretical_spin_rpm, rpm_after_shot, energy_to_piece_j, energy_lost_to_slip_j)`: An ideal shot.
- `theoretical_shot(*, wheel_rpm, wheel_diameter, inertia_kg_m2, piece_mass_kg, piece_diameter, style, piece_inertia_factor=)`: Exit speed and speed drop when a wheel grips a resting ball until they no longer slip.

### `frccad.calc.rope`

Rope, winch drums, pulleys and mechanical advantage.

- `Drum(barrel, flange, width, rope)`: A winch drum in mm.
  - `.layers`: Whole layers that fit inside the flanges.
  - `.diameter_at(layer)`: Diameter of the rope's centre on a layer; the first is 1.
  - `.length_on(layers)`: Rope held by the first `layers` layers, wound evenly without gaps.
  - `.capacity`: Rope that fits level with the flanges.
- `line_pull_n(torque_nm, diameter)`: Rope force from a torque on a drum or pulley of this diameter, measured at the rope's centre.
- `Tackle(parts, pulley_efficiency)`: A block and tackle.
  - `.advantage`: Load over pull when lifting, with the rope leaving over a fixed pulley.
- `Pulley(x, y, diameter=, turns=)`: A pulley in the plane of the rope.
- `route(pulleys)`: Length and wrap of a rope that runs round pulleys in order.

### `frccad.calc.shafts`

Shafts in combined bending and twist, on two or more bearings.

- `Span(start, end, section)`: A length of shaft with one cross-section, in mm from the shaft's start end.
- `ShaftLoad(at, fx=, fy=, torque_nm=)`: What acts on the shaft at one place, `at` mm from its start.
- `pull(torque_nm, *, diameter, toward, slack=)`: The sideways force on a shaft from a chain, belt or gear carrying `torque_nm`.
- `spans_of(part)`: The cross-sections along a shaft part, including turned ends, grooves, tapped ends and drilled holes.
- `analyse_shaft(spans, *, material, bearings, loads)`: Stress, deflection, twist and bearing loads.
- `yield_torque_nm(section, material)`: The pure torque at which a shaft starts to twist for good (von Mises: shear yield is 0.577 x yield).
- `PartLoad(part, force=, torque_nm=)`: What one part does to the shaft it sits on.
- `ShaftDuty(shaft, loads, speed_rpm, safety_factor=, max_deflection_mm=, life_hours=, supports=, bearing_ratings_from=, section=, material=)`: The worst steady load on one shaft, declared by the design so that validation can check it
- `declare(assembly, *duties)`: Record how part of an assembly is loaded or used, for validation to check.
- `declared(assembly, kind, prefix=)`: (path prefix, owning assembly, duty) for every duty of one kind in the tree.

### `frccad.calc.springs`

Springs: force, stored energy, and the limits that wreck them.

- `CompressionSpring(rate, free_length, solid_length, max_load_n=)`: `solid_length` is the length with every coil touching.
  - `.force_at(length)`: Negative: it pushes.
  - `.problems(*, shortest, longest, bind_clearance)`: `bind_clearance` is the gap you want left at the shortest length before the coils touch.
- `ExtensionSpring(rate, free_length, initial_tension_n, max_length=)`: `initial_tension_n` is the pull needed before the coils open; `max_length` is the maker's limit.
  - `.force_at(length)`: Zero when it is loose.
  - `.energy_j(length)`: Energy released if it lets go at this length.
  - `.length_for(preload_n)`: The length that gives a wanted preload.
- `ConstantForceSpring(force_n, max_extension)`: A coiled strip that pulls equally hard at any extension.
  - `.force_at(length)`: The same at any extension.
- `GasSpring(extended_length, stroke, force_extended_n, force_compressed_n)`: A gas strut that pushes.
  - `.energy_j(length)`: Energy released as it pushes out from this length to full extension.
- `coil_rate(*, wire_diameter, mean_diameter, active_coils, shear_modulus_mpa)`: Rate of a round-wire coil spring in N/mm: G d^4 / (8 D^3 n).
- `coil_stress_mpa(*, force_n, wire_diameter, mean_diameter)`: Peak shear stress in a coil, with the Wahl factor for curvature.

### `frccad.calc.stability`

Centre of mass and tipping.

- `CentreOfMass(mass, known_kg, centre, missing)`: `mass` is unknown when any part's mass is.
- `centre_of_mass(parts)`: Mass and centre of a posed assembly.
- `Tipping(limit_g, slope_deg, margin, over)`: `limit_g` is the acceleration, as a fraction of gravity, that lifts wheels off the floor.
- `tipping(centre, *, contacts)`: The easiest way to tip over.
- `max_centre_height(*, margin, grip)`: The highest centre of mass that cannot be tipped by its own wheels: margin / grip.
- `Stance(contacts, grip, poses=)`: Where the robot stands and how well it grips, declared so that validation can check tipping
  - `.rectangle(*, length, width, grip, poses=)`: Four wheels centred on the origin: `length` apart along X and `width` apart along Y.

### `frccad.calc.transmission`

Belt, chain and gear geometry, belt tension, and belt load ratings.

- `pulley_pitch_diameter(teeth, pitch)`: Timing pulley pitch diameter: `teeth x pitch / pi`.
- `sprocket_pitch_diameter(teeth, pitch)`: Chain sprocket pitch diameter: `pitch / sin(180 / teeth)`.
- `sprocket_outside_diameter(teeth, pitch)`: Approximate diameter over sprocket teeth: `pitch x (0.6 + cot(180 / teeth))`.
- `chain_clearance_diameter(teeth, pitch)`: Space to keep clear round a sprocket with its chain on: pitch diameter + pitch.
- `gear_pitch_diameter(teeth, diametral_pitch)`: Spur gear pitch diameter in mm.
- `gear_outside_diameter(spacing_teeth, diametral_pitch)`: Diameter over the teeth of a full-depth gear in mm: `(teeth + 2) / diametral pitch`.
- `gear_center_distance(spacing_teeth_a, spacing_teeth_b, diametral_pitch, extra=)`: Centre distance of two spur gears in mm.
- `Adjuster(wheel, travel)`: An idler that can be moved to tighten its belt or chain.
- `Wheel(x, y, radius, outside=, length_radius=)`: One wheel in a belt or chain loop, in the plane of the loop.
- `Contact(start_deg, wrap_deg, enter, leave)`: How a loop touches one wheel.
  - `.covers(wheel, angle_deg)`: Whether the belt lies on the wheel in this direction from its centre.
- `Pass(between, wheel, gap, covered)`: Where a loop goes past a wheel that it does not touch there.
- `Loop(wheels, contacts, spans, order)`: A closed belt or chain path, drawn anticlockwise, with one contact per wheel in the order given.
  - `.wraps`: Degrees of contact on each wheel, in the order the wheels were given.
  - `.teeth_off(first, second, seats, pitch)`: How far a chain's rollers miss the teeth of one wheel when they sit in another's, in pitches.
  - `.passes`: How near each straight and each arc comes to every wheel that it does not touch.
- `LoopError`: No belt can run round these wheels as described.
- `wrap_loop(wheels, length=)`: The path of a tight belt or chain round two or more wheels, in the order it visits them.
- `wrap_in_order(wheels, order)`: Like :func:`wrap_loop`, for wheel indices in the order an anticlockwise loop visits them.
- `trace_loop(wheels, order)`: The tangents and arcs in this order, without looking whether they run into a wheel further on.
- `fit_loop(wheels, length, move, along, limit=, order=)`: How far wheel `move` must travel along a direction for the loop to have exactly `length`.
- `pushes(loop, wheel)`: The way in which a wheel pushes on its loop, as a unit vector from its middle.
- `take_up(wheels, idler, length, pressed, released, room=, *, slack=, tight=, order=)`: How much closer together, and how much further apart, two wheels may be than given, in mm.
- `belt_length(teeth_a, teeth_b, pitch, center_distance)`: Pitch length of the belt that is exactly tight at this centre distance.
- `belt_center_distance(teeth_a, teeth_b, belt_teeth, pitch)`: Exact centre distance for two pulleys and one belt.
- `chain_length(teeth_a, teeth_b, pitch, center_distance)`: Chain length in pitches (links, counting inner and outer) for a tight loop.
- `chain_center_distance(teeth_a, teeth_b, links, pitch)`: Exact centre distance for two sprockets and a chain of `links` pitches.
- `even_links(links)`: The nearest even number of links.
- `wrap_angle(diameter, other_diameter, center_distance)`: Degrees of belt or chain contact on the wheel of `diameter`.
- `teeth_in_mesh(teeth, wrap_deg)`: Whole teeth touching the belt or chain, rounded down as Gates does.
- `BeltTension(effective, static, tight, slack, shaft_load)`: Forces in newtons for a belt under load.
- `belt_tension(torque_nm, pitch_diameter, *, wrap_deg=, static=, minimum_static=)`: Belt forces for a torque at the pulley of `pitch_diameter`.
- `BeltRating(utilisation, allowed_torque_nm, basis, problem=, note=, guide=, guide_basis=, overloaded=)`: `utilisation` is load over rating, 1.0 at the limit.
- `rate_belt(profile, *, width, belt_teeth, small_teeth, teeth_meshed, torque_nm, speed_rpm, service_factor=)`: Compare a load with the Gates torque table.
- `in_range(table, value)`: The entry of a `{"70-87": 0.8, "219+": 1.2}` table whose range holds `value`.
- `center_distance_tolerance(belt_pitch_length)`: How much the centre distance can vary, plus or minus, because belts are not all exactly as long.
- `static_tension(profile, width, which=)`: Gates' installation tension per span in newtons.

## Simulation

### `frccad.sim.advantagescope`

The robot as a 3D model for AdvantageScope, with one moving piece for each joint in the design.

- `ComponentPose(joint, x, y, z, quaternion)`: A WPILib `Pose3d` in the robot's coordinates: metres, and a rotation as a quaternion.
- `write_robot(assembly, folder, *, name, lod=)`: Write `Robot_<name>` in a folder and return it.
- `component_poses(assembly, pose=)`: What to publish for each component, in order, with the joints at `pose`.

### `frccad.sim.flow`

How many pieces came out of a run, how fast, and where they needed the most time.

- `Place(steps, came)`: A place where pieces stood, or a stretch of the way on which they were slow.
  - `.usual_s`: What the piece in the middle needed for its own size.
  - `.share_s`: What they needed in all, for each piece that has come this far.
  - `.ends`: The two ends of the longest stretch on which one of them was slow, as slow as is usual here.
- `Count(fed, passed, per_second, measured_by, seconds, verdict=, longest_wait_s=, wait_from_s=, stopped_s=, waiting=, lost=, places=, stuck=, arch=, arch_n=, feeder_set_pace=, notes=)`: Pieces that came out, and what became of the others.
  - `.left`: Pieces that were still inside, or waiting to come in, when the run ended.
  - `.jammed`: The run ended with pieces left, none got on, and no stand as long had cleared there before.
  - `.slow`: The places where a piece needed :data:`~frccad.sim.journey.LONG` or more for its own size.
  - `.look_at_s`: The best moment for a picture: the end, or when the slowest piece was at the first place.
  - `.report(look=)`: The result in words.
- `count(run)`: How many pieces went out through the scene's `exit`, how fast they came, and what held them up.

### `frccad.sim.journey`

How long each piece needed to get on by its own size, at every place on its way.

- `Step(piece, needed_s, stood, at, start_s, end_s, moved_mm=, way=, touching=, moving=, stalled=, brushed=, returns=)`: One piece at one place, where it needed `needed_s` with its way free to get on by its own size.
  - `.pressed`: What it touched, in words.
- `Journey(piece, size, times, where, waits, left=)`: One piece, at every :data:`TICK` while it was inside.
  - `.steps()`: Its slowest place, and every other one at which it needed :data:`LONG` or more, slowest first.
  - `.last_step()`: What it has done since it came within its own size of its last place, for a piece that is left.
  - `.got_nowhere(seconds)`: Whether it got on by less than a quarter of its size in so many seconds at the end.
  - `.got_past(at)`: Whether it was at this point, and is not there any more.
- `journeys(run)`: Every piece that was let go: first those that are gone, in that order, then the others.
- `gone(run)`: The s at which each piece went out through the exit or was lost, NaN for one that is left.
- `across(part)`: The largest distance across a piece, in mm: the diameter of a ball.

### `frccad.sim.lane`

Rollers that push balls along a wall, and a count of the balls that come out each second.

- `Lane(rollers=, pitch=, diameter=, gap=, width=, climb_deg=)`: A straight lane between a wall and a row of rollers, going up at `climb_deg` from level.
  - `.frame`: The lane in robot coordinates.
  - `.touch(ball)`: How far a ball travels while one roller touches it.
  - `.entry(ball)`: Where the middle of a ball of this diameter just touches the first roller and the wall.
  - `.exit`: A plane across the lane, just past the last roller, looking the way the balls go.
- `feed(part, *, at, speed_m_s=, count=, every_s=, wander=, seed=)`: Pieces that arrive one after another at `at`.
- `heap(part, *, low, high, count, wander=, seed=)`: A pile of pieces that all start at once, for example in a hopper.
- `fence(low, high)`: Four walls round the box of a :func:`heap`, for `Scene(obstacles=...)`.
- `most_per_second(*, ball, diameter, rpm)`: The most a lane can pass: balls that touch each other, rolling along the wall at half surface speed.

### `frccad.sim.mechanism`

The neutral model: a design as links, joints and motors, with nothing in it about any simulator.

- `Mass(kg, centre, inertia)`: Mass, centre and inertia about the centre.
  - `.about(frame)`: Inertia about the Z axis of a frame, in kg-m^2.
- `Motion(kind, at, lower=, upper=, home=, follows=, ratio=, offset=)`: How a link moves in its parent: about or along Z of `at`, which is in the parent's coordinates.
- `Link(name, parent=, motion=, parts=, mass=, unweighed=, colliders=)`: Parts that move together.
- `Actuator(motor, curve, joint, turns, efficiency, current_limit_a, rotor_inertia_kg_m2, inertia_kg_m2=, diameter=)`: One motor and the joint it moves.
- `Mechanism(name, links, actuators=, problems=, notes=, poses=, solids=)`: Links in an order in which each parent comes before its children.
  - `.moving`: Every joint.
  - `.pose(values=)`: The value of every joint, with followers worked out.
  - `.place(values=)`: Where each link is, in robot coordinates.
  - `.with_actuators(*more)`: The same mechanism with motors that the power model cannot see, such as one that winds a rope.
  - `.describe()`: What moves, what drives it, and what is missing, for a person to read.
- `mechanism(assembly, *, masses=, rotor_inertias=)`: Read links, joints and motors from a design.
- `as_placed(name, parts)`: The same parts in one flat assembly, each fixed where it is now.
- `mass_of(part, kg=)`: Mass, centre and inertia of one part, or the reason why its mass is not known.
- `combined(masses)`: Several masses, in the same coordinates, as one.

### `frccad.sim.mjcf`

A scene as an MJCF file, the format of the MuJoCo physics engine.

- `to_mjcf(scene)`: The scene as MJCF text.
- `contact(feel, step_s, *kg, surface=)`: MuJoCo's attributes for a piece of a mass on a surface or, with two masses, for two pieces.
- `drive_ratio(a, link)`: Radians, or metres, that the joint moves for each radian of the motor.

### `frccad.sim.run`

Runs a scene in MuJoCo and records what moved.

- `SimulationError`: The simulation could not start, or its result is not physical.
- `Lost(piece, at_s, touched, touched_s, where, speed_m_s)`: A piece that fell or flew out somewhere else than the exit.
- `Run(scene, times, where, speed_m_s, values, rates, amps, released, left, lost, notes, pushes=)`: What happened.
  - `.rows(start_s, end_s)`: The rows of every series from one time to another, at least one.
  - `.touching(piece, start_s, end_s)`: What a piece pressed on for at least half of that time, and how hard on average, the hardest first.
  - `.contacts(piece, start_s, end_s)`: For each thing that a piece touched: in what share of that time, and how hard while it did.
  - `.picture(assembly=, *, every=, at=)`: The design with the pieces drawn where they were, as in a photograph with a flashing light.
- `spot(at)`: A place in robot coordinates, for a person to look up in a picture.
- `engine()`: The `mujoco` module, or an error that says how to install it.
- `load(scene)`: The scene as MuJoCo's `MjModel` and `MjData`, at its start.
- `simulate(scene, seconds)`: Run a scene for a time, recording it 100 times a second.
- `size_of(shapes)`: The largest distance across a piece, in mm: the diameter of a ball.

### `frccad.sim.scene`

What to simulate: a mechanism, how its joints move, the game pieces, and how those grip and squash.

- `Measured(who, how, on)`: Who measured the grip and squash, how, and on what day.
- `Squash(force_n, mm)`: A push and how much flatter it made the piece.
- `Surface(friction, squash=)`: One surface that pieces touch.
- `Feel(squash, bounce, friction, surfaces, measured_by)`: How a game piece grips, squashes and bounces: numbers that a person has measured.
  - `.pattern(part)`: The first pattern that a part's path matches.
  - `.stiffness(surface=, name=)`: N for each metre that one side of a piece gives way on a surface; on a hard one when not given.
  - `.damping_ratio`: Of a piece on a hard floor: 0 bounces for ever and 1 hardly at all.
- `Piece(part, at, speed_m_s=, when=)`: A game piece that starts with its own origin `at` a point, in robot coordinates in mm.
- `Scene(mechanism, feel=, pose=, speeds=, volts=, free=, pieces=, obstacles=, exit=, exit_radius=, gravity_m_s2=)`: Everything that a simulator needs.
  - `.touchable`: Path of every part and obstacle that a piece can touch.
  - `.grips()`: Which parts got which surface, for a person to read.
  - `.moves(joint)`: `"set"`, `"volts"`, `"free"` or `"held"`.
  - `.speed(joint)`: The set speed in rpm, or mm/s for a slide, worked out for a follower.
  - `.mass_of_piece(piece)`: A solid piece of even density: a ball then resists spinning with 2/5 m r^2.
  - `.step_s`: Short enough for the stiffest contact in the scene, and a whole number of them in each record.
- `hold_speed(actuator, rpm)`: Volts that keep a joint near `rpm`, as a simple speed loop in robot code does.

### `frccad.sim.shapes`

A part as the few simple solids that a physics engine can collide quickly.

- `Box(frame, size)`: `frame` is at the middle.
- `Cylinder(frame, diameter, length)`: `frame` is at the middle, with Z along the axis.
- `Hull(frame, points)`: The convex solid round some points, which are in the coordinates of `frame`.
- `moved(shape, by)`: The same shape after `by` is applied to it, for example to go from part to robot coordinates.
- `corners(shape)`: Points whose convex hull is the shape.
- `ShapePart(kind, size=, points=)`: A shape as a part, for a picture of what the simulator sees.
- `shapes_of(part, *, hollow=)`: Simple solids that cover a part, in its own coordinates.
- `filled(part)`: How far a place inside the one simple shape of a part can be from the real part, in mm, or 0.
- `depth(part, middles, across)`: How deep a ball `across` mm wide really is in a part, for each place of its middle, in mm.

### `frccad.sim.trains`

What each motor turns, how fast, and which parts turn together.

- `Turning(name, parts, axis, moves_with, is_load)`: Parts that turn as one on bearings.
- `Reach(name, turns)`: One thing that a motor moves: a design joint, or a :class:`Turning` by name.
- `Train(motor, efficiency, reaches=, between=)`: One motor and everything it turns, nearest first.
- `find_trains(ctx, axes)`: `axes` holds the frame of each design joint, in robot coordinates at home.
- `rotor_inertia(motor)`: Of one motor, in kg-m^2.

## Rules and contracts

### `frccad.rules.robot`

What the rules need to know about a robot, read from its assembly.

- `CannotJudgeError`: A rule cannot be decided for this robot.
- `Circuit(feeds, breaker_a=, wire_awg=, fuse=, adapter_board=)`: One breaker or fuse on the power distribution device, and everything it feeds.
- `Reach(parts, out, out_pose, top, top_pose, bottom, bottom_pose, sides, crossing, joints)`: The furthest a moving body gets when its joints use their whole range.
- `RobotView(assembly, season, poses=, circuits=)`: One robot, seen through one season's definitions.
  - `.starting_known`: Whether the size at the start is known: a named pose, or nothing can get bigger than now.
  - `.match_poses`: Every named configuration.
  - `.body`: Everything except the bumpers.
  - `.require_floor()`: Heights only mean something when the wheels stand on z = 0.
  - `.zone`: The bumper zone's bottom and top, in mm above the floor.
  - `.zone_at_inspection`: The part of the zone that the inspection sheet insists on, which may be a little smaller.
  - `.bumper_map`: The bumper measurements, made once and shared by all bumper rules.
  - `.perimeter`: The taut string round the fixed parts that pass through the bumper zone.
  - `.frame_of(path, pose)`: Where one part sits, without placing the whole robot.
  - `.reaches`: How far each moving body can get.
  - `.sides_over(xy)`: The sides some points are beyond, ignoring minor protrusions.
- `turns_for_ever(joint)`: Whether a joint has no ends: a full circle and no more.
- `hull_points(xyz)`: Only the points on the convex hull.
- `points(placed)`: World positions of the outermost points of a part.
- `in_zone(placed, bottom, top)`: (x, y) of the part's surface between two heights: enough points to give its true outline there.
- `mass_of(part)`: The part's mass, without building the shape of bought parts.

### `frccad.rules.field`

Game pieces and field elements, as reference parts that are never counted as robot.

- `sourced(season, measure, what)`: One measured field value with its document.
- `GamePiece(id, size=)`: A game piece of any shape, centred on its own origin.
  - `.value(name)`: A number of the season's file, such as `value("diameter")`, in internal units.
  - `.unknown`: What nobody knows about it yet, and why: often its grip and how soft it is.
  - `.mass_properties()`: The season's mass, spread evenly through the shape.
- `game_piece(season, id, *, size=)`: A game piece by the manual's name, such as `game_piece(2026, "FUEL")`.
- `FieldElement(id)`: A field element drawn with a few plain solids.
  - `.value(name)`: A measured value, such as `value("passage_height")`, in internal units.
- `field_element(season, id)`: A field element by the manual's name, such as `field_element(2026, "TRENCH")`.
- `FieldFileError`: A field file is missing or is not the one the package describes.
- `field_folder()`: Where downloaded field files belong.
- `field_cad_file(season, folder=)`: The downloaded field STEP file of a season, checked against the package.
- `FieldCad(label=, only=, centred=, folder=)`: The official field CAD, or the pieces of it with a certain name.
- `field_cad(season, label=, *, only=, centred=, folder=)`: Official field CAD from `vendor_cad/fields`.
- `field_cad_labels(season, folder=)`: The name of every piece in the field STEP file, and how many times it occurs.
- `apriltag_frames(season, path=)`: Where every AprilTag is, by id, in the field frame: origin at the tag's middle, X out of its face.

### `frccad.rules.engine`

Judging a robot by a season's rules.

- `SeasonReport(robot, season, results, notices)`: What one season's package says about one robot.
  - `.ok`: True only when every rule is settled and the package is final and reviewed.
  - `.text(*, details=)`: The report as plain text.
- `judge(robot, season=, *, circuits=, confirmed=, poses=)`: Judge a robot by every rule of a season.
- `view_of(robot, season, *, circuits=, poses=)`: A robot seen through one season's definitions, ready for `judge` and `judge_rule`.
- `judge_rule(robot, id, confirmed=)`: Judge a robot by one rule.
- `package_notices(season)`: What every report must say about the package itself.

### `frccad.rules.limits`

Limits as evaluators see them, and the one place where a measurement is compared with a limit.

- `UnknownLimitError`: A rule needs one of its numbers, and the season package says that nobody knows it.
- `Limit(name, record)`: One numeric parameter of a rule, in internal units.
  - `.none`: The season sets no limit.
  - `.values`: The numbers of a list or a range.
  - `.at_inspection`: The inspection sheet's number, or the nominal one when the sheet gives none.
  - `.show(internal)`: A measurement in the limit's own unit.
- `Items(name, record)`: A list of part numbers or catalog ids that a rule names.
  - `.match(*names)`: Whether any of a part's names is on the list, ignoring case.
- `at_most(what, measured, limit, *parts, fix=, **more)`: Judge a maximum.
- `at_least(what, measured, limit, *parts, fix=, **more)`: Judge a minimum.

### `frccad.core.contracts`

Subsystem contracts: what each part of the robot is promised, so several people can design at once.

- `ContractError`: A contract file is wrong.
- `Box`: A box from corner `min` to corner `max`, in robot coordinates.
  - `.shared_with(other)`: The size of the space two boxes share, or None.
  - `.outside(points)`: How far each point is outside the box, in mm.
- `Space`: Where a subsystem may be.
  - `.always`: Whether it says where the subsystem may be on its way between two poses.
- `KeepOut`: Space that must stay empty, except for the subsystems in `allow`.
- `Holes`: A hole pattern in the plane of the mount.
- `Axial`: A shaft or a bore.
- `Mount`: One place where two subsystems meet.
  - `.frame`: The mount in robot coordinates.
  - `.interface`: What the host must offer, in robot coordinates.
  - `.place(interface)`: Where to put a part of the guest so that its interface meets this mount.
  - `.place_own(interface)`: Where to put a part of the host so that its interface *is* this mount.
- `Subsystem`: What one owner may use.
  - `.space_at(pose)`: The boxes that apply at a pose.
- `Limits`: Totals for the whole robot.
- `Shared`: A number that several subsystems read.
- `Breach(subsystem, message, fix=, known=, parts=, measured=, limit=, unit=, at=, pose=, minor=)`: One broken promise.
- `Contract`: The agreement for one robot.
  - `.value(name)`: A shared number in internal units: mm, kg, N, N-m, degrees or rpm.
  - `.mounts_of(subsystem)`: Every mount this subsystem must expose, on either side.
  - `.conflicts()`: Promises that cannot all be kept, found before anything is designed.
  - `.check(name, assembly, *, at=)`: How one built subsystem breaks its contract, on its own, before the robot exists.
  - `.check_robot(robot)`: How the subsystems of a finished robot break the contract.
- `parse_contract(text, name=)`: Read a contract from YAML text.
- `load_contract(path)`: Read a contract file.

## Checking

### `frccad.checks.suite`

Run every check on a design and report the result in words, in JSON and as an exit code.

- `BadRequestError`: The question was wrong, so no check was run: exit code 2.
- `validate(assembly, team=, season=, poses=, *, only=, contract=, subsystem=, circuits=, motor_limit=, confirmed=, socket_od_mm=, run=)`: Run every registered check, or those named in `only` by id or category.
- `ranked(report)`: Every finding, the one that matters most first.
- `exit_code(report)`: 0 clear, 1 problems, 3 nothing wrong found but something was not checked.
- `not_covered(report)`: What this report does not tell you, by reason.
- `Entry(findings, more)`: One numbered line of the printed report: findings that one change to the design puts right.
  - `.text()`: The first finding in full, then the words in which each of the others differs from it.
- `entries(findings)`: Findings of one check that have the same fix, together.
- `summary(report, *, most=)`: The report as plain text, worst first.
- `to_dict(report)`: The report as plain data.

### `frccad.checks.context`

What a check can see: the design, the poses to examine, and the team, season and catalog behind it.

- `Context`: Passed to every check.
  - `.parts`: Every part, with the joints at home.
  - `.examine(items)`: Yield each item and count it as examined.

### `frccad.checks.findings`

What a check reports, and how checks are registered and run.

- `Method`: How a check reaches its answer, so an approximation is never read as an exact result.
- `Finding(severity, message, parts=, fix=, measured=, limit=, unit=, at=, pose=, data=, check=, repeats=)`: One result.
- `Check(id, title, method, assumptions, limitations, run)`: A registered check and the documentation every check must carry.
- `check(id, title, method, *, assumes=, limits)`: Register a check.
- `run_each(context, ids)`: Run these checks one after the other.
- `run_checks(context, only=, run=)`: Run every check, or those whose id or category is listed in `only`.
- `covers(told, again)`: Whether `told` already reports the fault in `again`: the same parts and holes, and no milder.

### `frccad.checks.interference`

Finding parts that occupy the same space.

- `Overlap(a, b, volume, depth, at, exact, intended=)`: Two parts sharing space.
- `UncheckedPairError`: Two parts could not be compared, because a mesh has gaps and the exact solids gave no answer.
- `intended_contacts(assembly)`: Pairs of part paths whose join declares that they overlap on purpose.
- `Scene`: Meshes and boxes for one set of parts, reused across poses.
  - `.boxes(parts)`: World bounds as rows of (min x, y, z, max x, y, z), from the actual vertices.
  - `.overlap(a, b)`: (volume, mean depth, centre) of the mesh overlap; None when a mesh is unusable.
- `thick_part(solid, width)`: The largest place where a mesh solid is more than `width` thick in every direction, or None.
- `near_pairs(boxes, margin=)`: Index pairs whose boxes overlap, by sweeping along X.
- `exact_overlap(a, b)`: (volume, mean depth, centre) of the overlap between the true solids.
- `find_overlaps(parts, *, scene=, intended=, pairs=, exact=)`: Every pair of parts that shares real volume, deepest first.
- `motion_overlaps(assembly, poses, *, exact=)`: Overlaps at each pose.
- `sweep(assembly, joint, steps=, start=)`: Evenly spaced poses that move one joint through its whole range.

### `frccad.core.geometry`

Building, caching and meshing part geometry.

- `GeometryError`: A part produced no solid, or an invalid one.
- `Mesh(vertices, faces)`: Triangles in part coordinates, outward facing.
- `version_for(part)`: Of the code and the data that this part's shape can depend on.
- `cache_name(part, lod)`: Changes with the parameters of a part and with every file that its shape can depend on.
- `shape(part, lod=)`: The part's geometry in its own coordinates.
- `mesh(part, lod=, tolerance=, angle_deg=)`: Triangles for display and collision.
- `forget()`: Drop the in-memory cache.

## Files for the shop

### `frccad.export.bom`

Lists of what a design is made of: bill of materials, cut list, print list, hardware list and masses.

- `Price(low, high, currency, pack=, pack_known=, note=)`: What one pack costs.
- `Cost(low, high, unpriced)`: A total that never hides its gaps.
  - `.of(entries)`: Add up (name, pieces, price), buying whole packs.
- `chosen_row(component_id, part_number)`: The catalog's option row for a part number, or an empty dict when it has none.
- `pack_size(component_id, part_number=, *, row=)`: Pieces in one pack, or None when no source says.
- `price_of(component_id, part_number=, *, row=, currency=)`: The catalog price, in `currency` when the catalog has it, otherwise in the one it does have.
- `supply_warning(component_id, row, price=)`: Why an order may fail: the catalog says out of stock or discontinued.
- `Mass(known_kg, unknown, status)`: A total mass that says how much of it is missing.
  - `.of(lines)`: Add up (mass of one, paths of every instance).
- `BomLine(key, origin, name, quantity, used_in, shop_numbers, component_id, order_number, variant, manufacturer, material, unit_mass, price, geometry, notes, part=)`: One part number and every place it is used.
  - `.comes_with_another_part`: A moving piece of a bought unit, drawn by itself so that it can move, such as a swerve wheel.
- `Bom(assembly, lines, settings=, current_limits=, no_limit=)`: The bill of materials.
  - `.reference`: Things that are drawn but are not part of the robot.
  - `.mass()`: Everything on the robot, without reference parts.
  - `.mass_by_subsystem(depth=)`: Mass of each top-level subassembly.
  - `.cost()`: What it costs to buy every bought part new, in whole packs.
  - `.save(path)`: Write `.csv` (one row for each line) or `.json` (totals as well).
- `build_bom(assembly, *, currency=, settings=)`: Count every part in the assembly.
- `current_limits(assembly)`: The current limit in A of each motor, by its path, and the motors for which the design gives none.
- `limit_lines(limits, none)`: One line for each motor, for a list under :data:`SET_LIMITS`.
- `is_estimate(part)`: Whether the design says that nobody may cut this part yet, because its size is only an estimate.
- `saw_length(part)`: How long to saw a part: longer than the finished one when the lathe faces its ends afterwards.
- `unit_mass(part)`: The mass of one part in kg, or unknown.
- `variant_of(part)`: The size of a bought part, such as `10-32 x 1 in`, from the parameters that say what to buy.
- `run_length(part)`: The length in mm cut from a roll, such as for a wire or a chain, or None for anything else.
- `by_length(part)`: Whether a bought part is cut from something sold by the metre, foot or roll.
- `identity(line)`: What makes two lines the same purchase, even when they are bent or stretched differently.
- `robots_text(robots)`: What the quantities in a list are for.
- `subsystem(path, depth=)`: The subassembly a part belongs to: `"intake/roller/shaft"` is in `"intake"`.
- `HardwareLine(kind, thread, diameter_mm, length_mm, style, order_number, quantity, by_subsystem, robots=)`: One size of screw, nut, washer, insert or spacer, counted over the whole assembly.
- `hardware_list(design, *, robots=)`: Every fastener to buy, sorted by diameter, thread, length and type, for one order and one parts tray.
- `HubScrews(words, thread, length, buy=)`: The two screws that hold one roller hub in its tube.
- `hub_screws(hub)`: What holds a hub in its tube, from what its maker says about the kit.
- `Piece(label, length, width, quantity, ends, used_in, finished, estimate=)`: One part to cut.
- `Bar(pieces, offcut)`: One bar from the rack, in the order to cut it.
- `StockCuts(stock_id, label, bar_length, pieces, bars, too_long, notes, size=)`: Everything cut from one kind of stock.
- `cut_list(design, *, team=, kerf_mm=, robots=)`: Every made part, arranged on bars from the team's rack.
- `stock_id(stock)`: The inventory id of raw stock, such as `stock.tube-1x2x0.125-6061-t6`.
- `stock_label(stock)`: Raw stock in words: `"1 x 2 x 0.125 in 6061-T6 rectangular tube"`.
- `print_list(design, *, team=, robots=)`: Every printed part with its material, size and the printers it fits.
- `built_with(settings, rows)`: The rows with a column that says which settings of the design were changed, when any were.
- `save_table(path, rows, document)`: Write rows as `.csv`, or the whole document as `.json`.

### `frccad.export.dxf`

Full-size DXF drawings of flat plates, for paper templates or for a shop that cuts sheet.

- `Loop(corners=, circle=)`: A closed outline.
  - `.area`: Signed area; positive runs counter-clockwise.
- `Profile(outline, cutouts, holes, thickness, low, high, notes)`: A flat plate as seen from its `top` face, in mm.
- `flat_profile(part)`: The plate's outline, cutouts and holes, checked against what the part asks for.
- `write_dxf(part, path)`: Write the plate's profile at full size, then read it back and compare it.

### `frccad.export.glb`

The assembly as one GLB file, for the viewer, headless rendering and AdvantageScope-style tools.

- `scene_data(assembly, lod=)`: Everything about the assembly except its triangles.
- `write_glb(assembly, path, *, pose=, lod=, tolerance=, extras=)`: Write the assembly at one pose.
- `vertex_normals(m)`: Smooth within a CAD face and sharp between faces, because the kernel meshes each face separately.

### `frccad.export.meshes`

STL and 3MF files for 3D printing.

- `solid_mesh(part, *, lod=, tolerance=)`: Triangles of a part with shared corners joined, proven closed and of the right volume.
- `write_stl(part, path, *, lod=, tolerance=)`: Write a binary STL in millimetres, in the part's own coordinates.
- `write_3mf(part, path, *, lod=, tolerance=)`: Write a 3MF in millimetres with the part's name, number and colour.

### `frccad.export.reports`

The procurement report, and one call that writes every list for a design.

- `Need`: What has to happen for one item.
- `Substitute(component_id, part_number, name, same, rank)`: Another catalog part with the same key sizes.
- `ProcurementLine(need, name, component_id, order_number, variant, needed, free, missing, spares, spares_reason, price, supplier, lead_time_days, why, supply, used_by, substitutes)`: One thing the design needs, from every place it is used.
- `ToolPart(part, quantity, note)`: Something to buy that helps to make the robot and is not on it, such as a drill guide's bushing.
- `procurement_report(design, *, inventory=, team=, robots=, settings=, tools=)`: Compare what the design needs with what the team has.
- `substitutes(component_id, part_number=, *, row=, inventory=, limit=)`: Catalog parts with the same key sizes, easiest to get first.
- `write_reports(assembly, folder, *, inventory=, team=, robots=, settings=, tools=)`: Write every list for a design into one folder, and return the files.
- `write_part_files(design, folder, *, formats=, include_bought=)`: One file per distinct part and format, for the parts the team makes and prints.

### `frccad.export.step`

STEP files for Onshape, Inventor and SolidWorks, written once per part and read back before you get them.

- `ExportError`: A file could not be written, or did not match the design when it was read back.
- `Exported(path, format, parts, lost, notes=)`: A file that was written and checked.
- `StepPart(path, product, color, solids, volume, center)`: One part instance found in a STEP file, in the file's own coordinates.
- `write_step(assembly, path, *, pose=, lod=)`: Write the assembly at one pose, then read the file back and compare every part instance.
- `write_part_step(part, path, *, lod=)`: Write one part in its own coordinates, then read the file back and compare it.
- `shop_number(part)`: The number on the part's drawing, or empty.
- `product_name(part)`: Shop number or order number, then the description: `"INT-003 left support"`.
- `shape_notes(parts, lod)`: Which shapes are not the real thing, so that nobody measures a simplified part and trusts it.
- `clean_body(part, lod=)`: The part's geometry with nothing left over from this session.
- `private_name(path)`: A name beside `path` that no other program or thread writes to.
- `write_whole(path, data)`: Write a file so that nobody ever reads half of it, also when two programs write it at once.
- `part_color(part)`: Red, green, blue and opacity from 0 to 1, the same as in the viewer.
- `read_step(path)`: Every part instance in a STEP file, with its full path of instance names.

### `frccad.fab.assembly_sheets`

ASSEMBLY.pdf: how the parts go together, step by step, with pictures.

- `assembly_sheets(ctx, folder, *, settings=)`: Write the sheets of a design, or keep them when nothing has changed.

### `frccad.fab.assembly_words`

What the assembly sheets say: the steps, and each sentence of a step.

- `Book`: The orders of a design, and the names that its sheets use.
  - `.label(piece)`: What is written beside a piece in a picture: its shop number, or a short name.
  - `.name(piece)`: The whole name, without the number.
  - `.full(piece)`: The number and the name, or only the name.
- `is_block(m)`: Whether a piece is a subassembly.
- `side(way)`: The side of the robot that a direction points to, in the words that stand under a picture.
- `Chapter`: The steps in which one subassembly goes together, and what the sheet says in each.
  - `.hubs()`: Each tube that hubs carry, with its hubs, and with what else the screws of those hubs hold.
  - `.inserts(m)`: The rivet nuts and the like to set in a piece first, each with the path of the part it goes into.

### `frccad.fab.drawings`

Dimensioned shop drawings, one PDF per made part.

- `drawing(part, path, *, name=, revision=, quantity=, team=, use=)`: Write the drawing.
- `view_frame(part)`: Where to look at a part from: Z towards the eye, and X along the part.
- `stock_lines(part)`: What to take from the rack, and how to cut and turn it.
- `miter_words(part, angle, face)`: Which side keeps the long point, in the words painted on the tube.
- `tolerance_lines(part, team, rows)`: What the shop can hold, what the screws need, and which of those numbers is still a guess.
- `hole_cells(rows, end, uses=)`: Headings, cells and column widths of the hole table, for drawings and job cards.

### `frccad.fab.fits`

What each made part is for on the robot: where it goes, and what goes into each of its holes.

- `HoleUse(words, within=)`: One hole of a part.
- `Seat(side=, tags=)`: How a part with a card of its own lies on this one.
- `Through(how, other, groups, then=, hole=, seats=, behind=, outer=)`: Holes that are drilled through another part, or tried on it, as indexes into `part.holes`.
- `Loop(name, belt, low=, high=, needs=, shafts=, by=, play=, cure=, cure_apart=)`: A belt or a chain between two shafts.
- `Marked(words, hole)`: Holes that the drawing does not have, because only the part that goes in there shows where they are.
- `tags_of(part, rows, holes)`: The labels in the hole table of `part`, for indexes into its holes, in the order of the table.
- `part_key(part)`: Equal for parts that are one package.
- `called(part)`: The number and name of a made part, or what a bought part is called, with its part number.
- `find_uses(ctx)`: By :func:`part_key`, for every part that the shop makes.
- `whole(part)`: The part that the shop makes: a mirrored one has a number of its own.
- `keeps_drills_away(part)`: Whether a bought part has electronics, a motor or gears inside.

### `frccad.fab.fixtures`

Printed shop tools other than drill guides: each one says in `why` what it is worth printing for.

- `MarkingTool(made_for, part_id, face)`: A tool made from one version of one part.
  - `.place(part)`: Where the tool sits on the part, in the part's coordinates.
- `MiterGuide(end, across, depth, angle, run, long_side)`: A saddle with a slot along an angled cut.
  - `.cut_frame()`: On the cut plane at the long point: X along the cut, Z into the waste.
- `miter_guide(part, end, *, material=)`: A scribing guide for the angled cut at one end (`"start"` or `"end"`) of a tube.
- `PunchTemplate(corner, toward, size, marks, slip, fence, thickness=)`: A thin plate with a hole for a transfer punch at every hole centre.
  - `.punches()`: Transfer punch sizes to fetch.
- `punch_template(part, face, *, team=, material=)`: A template that marks every hole of one face with a transfer punch.
- `SquaringCorner(leg=, height=, wall=)`: An inside corner block.
- `BearingPressTool(bearing, ring=, slip=)`: A drift that pushes a bearing into its hole by the outer ring only.
  - `.interfaces()`: `push` meets the bearing's outer ring.
- `SpacingGauge(gap, tolerance=)`: A two-ended gauge for the gap between two rollers, or a roller and a plate.
  - `.between_rollers(centers, diameters, tolerance=)`: For two rollers whose shafts are `centers` mm apart.
- `PocketCoupon(bushing, clearances=)`: A strip of bushing pockets, each a little larger than the last, to find the fit that holds.
  - `.print_frame()`: Pockets down, the way a guide prints them.

### `frccad.fab.guides`

Printed drill guides made from a part's own holes.

- `Station(wall, x, y, finished, bushing, use=, both=)`: One bushing.
- `Setup(face, end=, shift=, locate=, chain=, tags=)`: One place where the guide is used.
- `DrillGuide(made_for, part_id, stations, setups, chip_gap, roof, press, slip)`: What every guide shares: bushings, setups, and the key of the part it belongs to.
  - `.revision`: The part version engraved on the guide.
  - `.wall_frame(wall)`: The work's surface under one wall: X along the work, Z out of it.
  - `.pocket(station)`: The top of a bushing pocket, with Z pointing down the drill's path.
  - `.place(part, setup)`: Where the guide sits on the part, in the part's coordinates.
  - `.face_under(part, at, station)`: The part's face under a bushing, when the guide is at `at` in the part's coordinates.
  - `.interfaces()`: `seat` meets the drilled face.
  - `.clamp_pads()`: Flat places on the roof for a clamp foot.
  - `.presses()`: Where a clamp foot or a clamp screw pushes on the work: on its surface, with Z pointing out.
  - `.rests_on()`: What locates the guide, and which way it is pushed to get there.
  - `.print_frame()`: Roof down on the bed: bushing axes are vertical and nothing overhangs.
  - `.fittings()`: What to buy for this guide: its bushings, and its clamp screws with a nut for each.
  - `.hardware()`: What to put into the print before it is used.
- `TubeGuide(style, across, depth, datum_wall, datum_face, span, has_stop, slack, screws=, pads=, clamp_thread=)`: A guide for rectangular tube.
  - `.print_frame()`: A sleeve stands on its stop.
- `print_strength(material)`: Datasheet strength in the plane of the layers, MPa.
- `PlateGuide(thickness, corner, toward, edges, size, pads=, fences=)`: A guide that covers one corner of a plate, with a fence along its two datum edges.
  - `.place(part, setup)`: A plate guide is drawn where it is used, so there is nothing to shift.
  - `.fence`: How far the fence reaches down the plate's edge.
  - `.line`: Which of `edges` the side marked LINE is parallel to: the longer side.
- `ShaftGuide(across_flats, span, has_stop, screws, peep, clamp_thread=)`: A V-block with a bushing over it, for drilling across a hex shaft.
  - `.rests_on()`: The V stops the shaft going down or to either side.
  - `.print_frame()`: Standing on its base, with the bushing axis vertical.

### `frccad.fab.index`

READ-FIRST.pdf: everything there is to make, with a picture of each part, and what the design says.

- `Entry(part, quantity, use=, picture=)`: A line of the list of parts.
- `Pictures`: Pictures of single parts, and of the whole robot with one part in orange.
  - `.where(placed)`: The robot from the front left, with these parts in orange.
  - `.alone(p)`: A part by itself, lying along the page.
- `read_first(assembly, folder, entries=, *, settings=, without=, sheets=)`: The list of parts, and the notes of the design with a box to tick for each.

### `frccad.fab.order`

In which order an assembly goes together, found by taking it apart.

- `Move(name, parts, group, way=, fasteners=, covered_by=, first=)`: One piece that goes on, with what fastens it to the pieces that are already there.
  - `.screws`: Its fasteners, with those of what went into it first.
- `build_orders(ctx)`: The order in which each subassembly goes together, and at the end the whole.
- `group_of(root, path)`: The name that a piece shares with its neighbours: `drive` for `drive_belt` and `drive_plate`.
- `on_shaft(p)`: The path of the part along whose axis a part was put.
- `put_on(p)`: The path of the part that a part was put on.
- `gripped(f)`: The parts that a fastener really goes through or into, from its head to its tip.
- `between(f)`: The washers that lie between two parts.
- `holds(f)`: Paths of what a fastener goes through or threads into, without its own nut and washers.
- `real(p)`: The part, or the one that it is the mirror image of.
- `hubs_in(tube, parts)`: The hubs in the ends of a roller tube or a winch drum: the middle of their plug is inside it.
- `wheels_of(study, loop)`: The pulleys of a belt or the sprockets of a chain, from where its loop bends.

### `frccad.fab.packages`

Everything needed to make one part, in one folder.

- `PartPackage(folder, index, revision, version, rebuilt, files, notes=, was=, stop=)`: What was written, or found up to date.
- `OnRobot(use, where, settings=)`: What a job card can say only when the design is known that the part is in.
- `PackagesError`: Some parts have no package.
- `part_package(part, folder, *, name=, quantity=, team=, style=, base_url=, pictures=, force=, about=)`: Write the package of one part into `folder/<part id>`, or keep it when nothing has changed.
- `part_packages(assembly, folder, *, team=, settings=, workers=, told=, **options)`: A package for every different made part in an assembly, each with the number to make.
- `guide_tools(assembly, *, team=)`: What to buy for the printed drill guides of a design: bushings, clamp screws and nuts.
- `next_letter(letter)`: A, B, ...
- `on_short_stock(part, tool, setup=, room=)`: A guide on the part for a picture, with a long part cut short so that the guide is easy to see.

### `frccad.fab.pictures`

Pictures of parts for paper: flat colours and black edges, drawn here, so no browser is needed.

- `Item(corners, color=)`: One thing to draw: triangles in world coordinates, mm.
- `View(eye, center, scale, size)`: A direction to look from, and the part of the world that the picture shows.
  - `.axes()`: Right, up and towards the viewer, as rows.
  - `.project(points)`: Pixels from the top left corner, and the distance towards the viewer in mm.
- `fit(corners, eye, size, sides=)`: The view that shows all of these triangles.
- `look_at(items, view)`: Which item one sees at each pixel, or -1.
- `draw(items, view, *, through=)`: A picture of the items as they stand.
- `show(picture, items, view, which)`: The same picture with these items on top, paler where something hides them.

### `frccad.fab.planning`

Working out which guides a part needs: which faces, how many pieces, and which bushings.

- `Shot(tag, face, x, y, hole, both=)`: One push of the drill: a hole as seen from the face it is drilled from.
- `drill_guides(part, *, faces=, skip=, style=, together=, team=, material=)`: The printed guides that drill a part's holes.
- `goes_through_both(part, hole)`: Whether a hole goes through both walls of a rectangular tube.
- `shots(part)`: Every hole, as it is seen on each face where it comes out of a tube.
- `drilled_by(part, guide, setup, at=)`: What one setup drills: (hole label, the face of each wall that the drill goes through).
- `not_drilled(part, done)`: The holes that are left, as (label, face).
- `work_depth(part, hole, *, both)`: How far the drill goes below the surface: the hole's depth, one wall, or right through.
- `drill_needed(guide, station, depth)`: How much drill must stick out of the chuck: guide, metal, the drill's point and 2 mm more.
- `error_stack(guide, setup, team)`: What adds to the error of a hole's distance from the start end, in mm, worst case.
- `place_error(guide, setup, team)`: How far a hole may be from its place, measured from the end or edges that the guide is pushed against.
- `group_error(part, guides, tags, team)`: How far holes may be from their places among each other, in mm, worst case: what a bolt pattern needs.
- `shafts_error(part, guides, first, second, team)`: How far the distance between two shafts may be off, in mm, worst case, from the holes that hold each.
- `placed_errors(part, guides, team)`: How far each hole may be from its place on the part, in mm, by its label.
- `turned_error(part, guide, team, start=)`: How far the last hole of a guide with a LINE may be from its place, in mm: the first hole's error, and what turns with a line whose ends are each as far off as a mark made by hand.
- `far_wall_error(guide, station, depth)`: How far a drill can lean by the far wall: clearance x (1/2 + distance / bushing length).
- `Point(wall, x, y, hole, tag, pin=)`: A hole on a wall of the guide.
- `choose_bushings(points, press)`: A bushing for each point, small enough to leave plastic between neighbours.
- `Window(end, locate, shots, pins=)`: A stretch of the part drilled in one setup.
- `split(items, length, room, moves)`: Stretches no longer than `room` from stop to last bushing, for as many of the shots as they reach.
- `Drilled(bore, chain)`: What is known about a hole once a guide has made it: the next guide may be pinned there.
- `tube_variation(size)`: How far the outside of extruded tube may be from its nominal size, away from the corners.
- `clamps_reach(part, guide)`: How far from the nearest edge of the blank its farthest CLAMP mark is, in mm.
- `group_guides(part, groups, *, pins=, skip=, team=, material=)`: Guides for groups of holes in a plate that must fit something bought, wherever they are on the plate.
- `why_no_guide(part, tags, team)`: Why no printed guide holds these holes, and what the designer can do.

### `frccad.fab.printed`

Shared base for the printed shop tools: guides, templates and assembly fixtures.

- `PrintedTool(material=, engraved=)`: Something printed for the shop.
  - `.without_text()`: The same tool without its engraving.
  - `.print_frame()`: Turns the part the way it is printed: bed below, build direction up.
  - `.write_stl(path)`: Write a binary STL in mm, turned for printing and resting on the bed.
- `box(at, x, y, z)`: A box between two limits on each axis of a frame.
- `rod(at, diameter, z)`: A cylinder on a frame's Z axis between two heights.
- `cone(at, bottom, top, z)`: A cone on a frame's Z axis; `bottom` is its diameter at the lower height.
- `hexagon(at, across_flats, z)`: A hex prism on a frame's Z axis, with a corner on +Y.
- `join(solids)`: Fuse solids in one operation.
- `engrave(lines, at, room, size=, smallest=)`: Cutters for text centred on a surface whose outward direction is the frame's Z.

### `frccad.fab.sheets`

Letter-size PDF pages for the shop, drawn in millimetres, black on white so any printer will do.

- `Drawing2(visible, hidden=)`: Lines of a view, in mm of the real part, with the view's origin at (0, 0).
  - `.limits()`: (left, bottom, right, top).
- `look(part, eye, up, at=)`: The part's edges seen from the direction `eye`, with hidden edges apart.
- `Sheet`: A PDF being written.
  - `.text(x, y, words, *, size=, bold=, align=, turn=, color=, halo=)`: Write one line.
  - `.paragraph(x, y, words, width, *, size=, bold=)`: Write wrapped text from its first baseline down.
  - `.arrow(a, b, *, width=, head=)`: A line from `a` to `b` with a filled head at `b`.
  - `.draw(view, at, scale, *, hidden=, width=)`: Draw a view with its origin at `at`.
  - `.image(path, x, y, w, h)`: Fit a picture into a box, centred, without stretching it.
  - `.pixels(pixels, x, y, w, h)`: A picture as rows of (red, green, blue) bytes, stretched to a box of the same shape.
  - `.qr(data, x, y, size)`: A QR code with its lower left corner at (x, y), including the quiet border it needs.
  - `.table(x, y, heads, rows, widths, *, size=, floor=, pad=)`: A ruled table from its top edge down.
  - `.next_page(heading=)`: Go on, on a new page.
- `has_mark(path, mark)`: Whether a file is there that was written with this mark.
- `wrap(words, width, size, *, bold=)`: Split text into lines no wider than `width` mm.
- `inches(length)`: `1.000`: three decimals, because that is what a digital caliper shows.
- `both(length)`: `0.250 in (6.35 mm)`.
- `spread(wanted, gap, low, high)`: Positions close to the wanted ones, at least `gap` apart, for labels beside a view.

### `frccad.fab.shop`

How a part is measured and named in the shop: datum edges, hole labels and drill bushings.

- `FabError`: A guide, template or sheet cannot be made for this part.
- `HoleWithoutBushingError`: One hole cannot have a bushing.
- `HolesTooCloseError`: Two holes, `first` and `tag`, leave no room for two bushings.
- `refuse_to_make(assembly)`: Stop when a design says that nobody may build it, in a note that starts with `DO NOT MAKE`.
- `code_version()`: Changes when the code that writes papers, the shapes, the catalog or the team's numbers change.
- `stamp(part)`: The six characters that tie a printed guide or a sheet to one exact version of a part.
- `tag_list(tags)`: Hole labels for a sentence, with three or more in a row in short: `A1, A2, B1 to B14, C3`.
- `place_list(places)`: The same for (hole, wall) pairs.
- `Datum(end, edge, x0, y0, side, way=)`: The two edges that a face is measured from.
  - `.measure(x, y)`: Distances from the datum end and from the datum edge, both positive on the part.
- `datum(part, face)`: Where to measure a face from.
- `is_shaped(part)`: Whether a plate is more than a rectangle, so that its outline must be cut from a drawing.
- `as_drilled(part)`: The part as it is when a guide goes on it.
- `tag_words(tags, to=)`: Hole labels in short: `A1 to A4` when none is left out between them, else every one of them.
- `outline_corners(part, face)`: The end points of every straight edge of a face.
- `face_limits(part, face)`: The least and the greatest X, and the same for Y, of a face with straight or round edges.
- `HoleRow(tag, face, from_end, from_edge, edge, drill, hole, hollow=)`: One line of the hole table.
  - `.is_for(part, hole)`: Whether this line is that hole of the part.
  - `.action`: What to do, in the words a student sees.
- `hole_table(part)`: Every drilled hole with its label, in the order it is marked out.
- `DrillBushing(component_id=)`: A hardened steel sleeve that guides the drill.
  - `.length`: Length of the body that sits in the pocket, below the head if there is one.
  - `.body`: Largest body diameter.
  - `.head`: (diameter, height) of the head, or None for a headless bushing.
- `drill_bushing(number)`: The same bushing each time, because planning the guides asks for it very often.
- `bushing_choices(diameter)`: Bushings whose bore is this drill size, best first.
- `pilot_choices(hole)`: Bushings for a pilot hole, when no bushing matches the finished size.
- `is_drilled_on_lathe(part, hole)`: Whether a hole is in the middle of the end of a round bar, where the lathe drills it.

### `frccad.fab.steps`

The words of a job card: what to fetch, what to do in which order, and what to check at the end.

- `Step(title, words, picture=)`: One thing to do.
- `plan_work(part, guides, team, use=)`: `guides` are (file name, guide) pairs, in the order they are used.
- `shop_notes(part)`: The lines that a part has for its own job card.
- `DrilledThrough(rule, places)`: Holes that get their place from another part, because no guide is good enough for their screws.
  - `.later`: The labels of the holes that no guide drills.
- `drilled_through(part, use, team)`: The holes to drill through a part that is made first.
- `must_fit(part, use)`: Every bolt pattern that meets threads that a maker has cut: how far each of its holes may be off, the labels of its holes, its rule, and which group of that rule it is.
- `machines(part, use=)`: What the part has to be taken to, for a list of the work.

### `frccad.fab.templates`

Full-size paper templates: tape one on, line up two edges, and punch the hole centres.

- `Mark(tag, x, y, diameter, words)`: A hole as it is seen on one face.
- `Piece(face, x, y)`: One rectangle of a face that fits on a page, in the face's coordinates.
- `has_template(part)`: Whether there is anything to print: holes in a flat face, or the shape of a plate.
- `paper_template(part, path, *, faces=, title=)`: Write a 1:1 PDF of every face with holes, and of the outline of a shaped plate.
- `pieces(part, face, marks)`: Cut a face into page-size rectangles, moving a boundary that would cut through a hole.

### `frccad.fab.validate`

Checking a guide against the part it is for.

- `DrillPath(diameter, length)`: The space a drill sweeps, from above the guide down to the far side of its cut.
- `Ring(inner, outer, length)`: The plastic that must be there round a pocket.
- `put_on(part, guide, setup=)`: The guide on the part, with its bushings pressed in, joined by the faces that really touch.
- `check_guides(part, guides, team=)`: Run every fixture check on every setup of these guides.
- `Hollow(axis, diameter, low, high)`: A cylindrical hole found on a solid: a point on its axis, its direction and its diameter.
- `hollows(part)`: Every inside cylinder of a part's solid, in the part's coordinates.
- `check_seating(ctx)`: Joins compare the named faces.
