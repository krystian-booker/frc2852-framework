<!-- The original project brief, verbatim. Requirements live here; status lives in PROGRESS.md. -->

# Project — FRC Parametric CAD Framework

## Objective

Build a comprehensive, reusable, Python-based parametric CAD framework
using Build123d, specifically designed to enable AI agents to autonomously
design mechanically realistic, manufacturable and competition-ready FIRST
Robotics Competition (FRC) robots.

This project is being developed in preparation for the 2027 FRC season
for Team 2852.

The eventual goal is to provide an AI agent with the 2027 game manual,
field CAD, game piece specifications and our team's manufacturing
constraints, and have it independently research, conceptualize, design,
validate and generate an entire FRC robot.

We are NOT designing the 2027 robot yet.

We are building the underlying engineering framework, component library,
validation infrastructure, visualization tools and agent documentation
necessary to make that possible.

Treat this as a serious, long-term engineering software project.
Prioritize accuracy, maintainability, extensibility, performance and
ease of use by future AI agents.

The framework should also be approachable for students who may
eventually contribute to its development.

## 1. Initial Research

Before implementing the framework, thoroughly research the current
state of programmatic mechanical CAD and AI-assisted FRC design.

Investigate:

- Build123d and its latest stable capabilities.
- Open CASCADE.
- Existing programmatic CAD component libraries.
- Existing FRC CAD libraries and automation projects.
- FRC mechanical design best practices.
- Parametric assembly architecture.
- Mechanical constraint and joint systems.
- Efficient interference detection.
- CAD rendering and automated visual inspection.
- Existing AI agent CAD workflows.
- Engineering simulation and validation libraries.
- STEP interoperability with Onshape, Inventor and SolidWorks.

Specifically investigate the following projects:

https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot

https://www.chiefdelphi.com/t/climbing-the-agentic-cad-exponential-a-step-change-in-vibecading/527436

https://www.chiefdelphi.com/t/astra-a-new-paradigm-for-frc-vibecading/523880

https://github.com/gumyr/build123d

Study their architecture, successes, limitations and opportunities
for improvement.

Research publicly available CAD releases, technical binders, design
resources and Open Alliance documentation from successful FRC teams,
including but not limited to:

- 254
- 1114
- 2056
- 1690
- 6328
- 1678
- 2910
- 4414
- 971
- 1323

Use these resources to understand how successful FRC robots are
actually designed, manufactured, assembled and maintained.

Investigate existing solutions before reinventing functionality.

Document the research, architectural decisions and implementation
roadmap before beginning substantial implementation.

Proceed with implementation after planning without waiting for approval.

## 2. Team 2852 Manufacturing Constraints

All generated designs must respect the following manufacturing
capabilities and limitations.

These constraints should be represented programmatically through a
configurable team manufacturing profile.

### General Design Philosophy

Prioritize:

- Commercial off-the-shelf components.
- Simple, reliable mechanical designs.
- Common FRC construction techniques.
- Easily replaceable components.
- Modular mechanisms.
- Easily manufactured replacement parts.
- Low manufacturing complexity.
- Low assembly complexity.
- Accessibility for maintenance.
- Robustness against competition impacts.
- Low center of gravity.
- Efficient packaging.
- Standardized fasteners and bearings.
- Minimal dependency on specialized manufacturing equipment.

Avoid unnecessarily complicated mechanisms and custom machining
when commercially available alternatives exist.

Do not assume access to the manufacturing capabilities of elite
well-funded FRC teams.

### Aluminum Tubing

Our primary structural material is standard FRC aluminum rectangular
tubing, believed to be 1 x 2 inches.

Support common commercial FRC tubing dimensions and wall thicknesses.

The exact available wall thickness, alloy and stock lengths have not
yet been confirmed. Make these configurable and document assumptions.

Available manufacturing processes:

- Cutting to length.
- Straight cuts.
- Angled cuts.
- Basic notching.
- Drilling.
- General hand-tool operations.

Do not assume access to CNC tube processing.

Avoid complex pockets, extensive lightening patterns and geometries
requiring precision CNC milling.

Prioritize designs that can be manufactured using saws, drills,
templates and simple fixtures.

### Half-Inch Hex Shaft

We use standard 0.5-inch hex shaft measured across flats.

Available manufacturing processes:

- Cutting to length.
- Lathe operations.
- Turning down ends.
- Drilling.
- Tapping.
- Chamfering.
- Other reasonable basic lathe operations.

Support configurable shaft materials, lengths, end treatments,
retention methods and machining operations.

### Aluminum Sheet

Aluminum sheet is available but should be used conservatively.

Acceptable applications include:

- Small brackets.
- Simple mounting plates.
- Reinforcement plates.
- Small gussets.
- Basic adapters.

Avoid:

- Large custom aluminum side plates.
- Large routed aluminum structures.
- Complex CNC machined plates.
- Designs dependent on sheet metal bending.
- Designs requiring a press brake.
- Extensive precision machining.

Prefer commercially available gussets, brackets and structural
extrusions where practical.

### Polycarbonate / Lexan

Polycarbonate sheet is available.

Support common sheet thicknesses and reasonable applications including:

- Intake side panels.
- Game piece guides.
- Hoppers.
- Protective covers.
- Electrical mounting panels.
- Lightweight structural applications where justified.

Assume basic cutting and drilling capabilities.

Do not assume access to CNC routing or specialized forming equipment
unless subsequently added to the team manufacturing profile.

### 3D Printing

We have extensive access to 3D printing and may use as many printed
components as necessary.

Support applications including:

- Spacers.
- Belt guides.
- Game piece guides.
- Sensor mounts.
- Camera mounts.
- Electronics mounts.
- Cable management.
- Protective covers.
- Indexing components.
- Bearing mounts where mechanically appropriate.
- Custom rollers and hubs where appropriate.
- Assembly fixtures.
- Drill guides.
- Manufacturing templates.

Support configurable printing capabilities, materials, build volumes,
clearances, tolerances and print orientations.

Account for layer adhesion, anisotropic strength, heat, creep,
wear and impact loading.

Do not assume printed components are suitable for high-load structural
applications without engineering justification.

### Other Manufacturing Capabilities

Do not assume access to:

- CNC mills.
- CNC routers.
- Waterjet cutting.
- Laser cutting.
- Welding.
- Press brakes.
- Custom gear manufacturing.
- Specialized industrial manufacturing equipment.

Prefer designs that can be manufactured entirely in-house.

Any outsourced manufacturing must be explicitly identified and
justified.

## 3. Team Hardware Profile

Build a reusable component database that supports manufacturer CAD,
accurate mechanical interfaces and engineering properties.

The following hardware represents our intended configuration.

### Control System

- SystemCore for the 2027 season.
- Compatible power distribution hardware.
- Compatible FRC radio and networking hardware.
- Compatible CAN hardware.
- Standard FRC wiring and electrical components.

Research current official 2027 documentation and manufacturer
specifications.

Do not assume that legacy roboRIO electrical architecture,
component compatibility or legal requirements remain unchanged.

Where 2027 specifications are unavailable, create clearly marked
provisional definitions that can be updated later.

### Drivetrain

- SDS MK4i swerve modules.
- Support commercially available MK4i gearing configurations.
- Support left/right or orientation variants where applicable.
- Support compatible motor mounting configurations.
- Support accurate steering and drive geometry.
- Support wheel replacement and service clearances.
- Support accurate mounting hole patterns.

Research the exact compatibility between MK4i hardware and our
permitted motors, including required adapters and pinions.

Do not invent compatible configurations.

### Permitted Motors

The following motors are the only permitted motors for generated
robot designs under our current team profile:

- REV NEO Vortex.
- REV NEO.
- REV NEO 550.

Support compatible:

- REV SPARK Flex.
- REV SPARK MAX.
- Motor adapters.
- Motor pinions.
- Gearboxes.
- Motor mounting plates.
- Encoder configurations.

Do not use Kraken, Falcon, CIM or other motors unless the team
hardware profile is explicitly changed.

Research electrical and mechanical compatibility for each combination.

### Bearings

Prioritize standard FRC half-inch hex bearings.

Support common commercially available:

- Flanged hex bearings.
- Unflanged hex bearings.
- Round bore bearings.
- Thin-section bearings.
- Bearing blocks.
- Bearing retention hardware.
- Bushings.
- Shaft collars.
- Thrust bearings where appropriate.

### Component Suppliers

Prioritize common FRC suppliers including:

- REV Robotics.
- West Coast Products.
- AndyMark.
- Thrifty Bot.
- VEX Robotics.
- SDS.
- CTR Electronics.
- Studica.
- Other established FRC suppliers.

Prefer components reasonably obtainable by a Canadian FRC team.

Do not assume an item is currently available, legal or compatible
without verification.

## 4. Component Library

Develop an extensive reusable component library covering common FRC
mechanical and electrical components.

The library should support at minimum the following categories.

### Structural

- Rectangular aluminum tubing.
- Square aluminum tubing.
- Round tubing.
- Aluminum angle.
- Aluminum channel.
- Structural extrusions.
- Commercial gussets.
- Commercial brackets.
- Polycarbonate sheet.
- Aluminum sheet.
- Parametric plates.
- Standoffs.
- Spacers.

### Power Transmission

- Half-inch hex shafts.
- Round shafts.
- Dead axles.
- Live axles.
- Shaft collars.
- Keys and retention hardware.
- Commercial spur gears.
- Commercial bevel gears.
- Timing pulleys.
- Timing belts.
- Chain.
- Sprockets.
- Belt tensioners.
- Chain tensioners.
- Idlers.
- Hubs.
- Couplers.
- Gearboxes.
- Planetary gearboxes.
- REV MAXPlanetary components.
- Commercial reduction systems.

### Game Piece Manipulation

- Compliant wheels.
- Omni wheels.
- Traction wheels.
- Flywheels.
- Rollers.
- Roller tubing.
- Roller hubs.
- Silicone tubing.
- Surgical tubing.
- Flat belts.
- Conveyor belts.
- Grip tape and compliant surfaces.

### Linear Motion

- Commercial elevator components.
- Linear rails.
- Bearings.
- Carriages.
- Cascade and continuous rigging components.
- Cable.
- Rope.
- Pulleys.
- Winches.
- Gas springs.
- Constant-force springs.

### Fasteners

Support commonly used FRC imperial and metric hardware.

Include:

- Socket head cap screws.
- Button head screws.
- Flat head screws.
- Hex bolts.
- Shoulder bolts.
- Machine screws.
- Nuts.
- Locknuts.
- Washers.
- Rivets.
- Rivnuts.
- Threaded inserts.
- Retaining rings.
- Common shaft retention hardware.

Support real commercially available lengths and thread specifications.

### Electrical

Include current compatible versions of:

- SystemCore.
- Power distribution hardware.
- Radio.
- Main breaker.
- Robot signal light where applicable.
- REV motor controllers.
- Batteries.
- Battery connectors.
- Battery mounts.
- CAN hardware.
- Encoders.
- Limit switches.
- Proximity sensors.
- Beam break sensors.
- Gyroscopes.
- Cameras.
- Vision coprocessors.
- Ethernet hardware.
- Connectors and cable management.
- Common electrical mounting hardware.

### Robot-Specific Components

- SDS MK4i swerve modules.
- Wheels.
- Bumpers.
- Bumper mounting systems.
- Battery retention systems.
- Electronics mounting systems.
- Common drivetrain mounting configurations.

## 5. Component Data Requirements

Each commercial component should support structured metadata including:

- Unique component identifier.
- Manufacturer.
- Manufacturer part number.
- Product name.
- Product URL.
- CAD source URL.
- Datasheet URL.
- Source retrieval date.
- Revision.
- Physical dimensions.
- Mass.
- Center of mass where known.
- Material.
- Mounting interfaces.
- Mounting hole patterns.
- Shaft interfaces.
- Mechanical connection points.
- Electrical connection points.
- Connector orientations.
- Clearance requirements.
- Service access requirements.
- Available configurations.
- Compatible components.
- Manufacturing tolerances where known.
- Engineering properties.
- Estimated cost and currency where available.
- Verification status.
- Licensing and redistribution information.

Create a structured provenance system.

Every important engineering value should be traceable to its source.

Clearly distinguish between:

- Manufacturer verified.
- Measured from manufacturer CAD.
- Calculated.
- Estimated.
- Provisional.
- Unknown.

Never fabricate manufacturer specifications, purchasing information,
part numbers or mechanical dimensions.

Unknown information must remain explicitly unknown.

## 6. Manufacturer CAD Acquisition

Where publicly available, obtain official manufacturer STEP models
and technical drawings.

Develop a reusable asset management system capable of:

- Downloading publicly accessible manufacturer CAD.
- Recording source URLs.
- Checking file integrity.
- Tracking revisions.
- Caching imported geometry.
- Normalizing coordinate systems.
- Normalizing units.
- Extracting relevant dimensions.
- Validating bounding boxes.
- Associating models with component definitions.
- Detecting missing assets.
- Regenerating derived assets.

Respect manufacturer licensing and redistribution requirements.

Keep restricted vendor assets outside the distributed source code
repository and provide reproducible acquisition instructions.

If a CAD model cannot be obtained, support a simplified parametric
representation based on verified dimensions.

Clearly identify simplified or incomplete representations.

## 7. Levels of Geometric Detail

Implement multiple geometry representations for every applicable
component.

### LOD 0 — Envelope

Simple bounding volumes.

Used for:

- Initial packaging.
- Architecture exploration.
- Broad-phase collision detection.
- Rapid concept generation.

### LOD 1 — Mechanical

Accurate functional geometry including:

- Mounting holes.
- Shafts.
- Bearing surfaces.
- Mechanical interfaces.
- Connector envelopes.
- Relevant external geometry.

Used for:

- Detailed mechanism design.
- Assembly generation.
- Mechanical validation.
- Interference testing.

### LOD 2 — Detailed

Complete manufacturer CAD or high-detail equivalent.

Used for:

- Final assembly.
- Visualization.
- Detailed verification.
- STEP export.
- Design reviews.

Switching levels of detail must preserve coordinate systems,
mounting interfaces and assembly placement.

Avoid modeling unnecessary threads, internal motor geometry and
other expensive details during routine development.

## 8. Parametric Programming Interface

Create a clean, intuitive Python API optimized for both human
developers and AI coding agents.

The following is illustrative, not a required implementation:

    motor = NeoVortex()
    gearbox = MaxPlanetary(motor=motor, stages=[3, 4])

    shaft = HexShaft(
        across_flats=inch(0.5),
        length=inch(18)
    )

    tube = RectangularTube(
        width=inch(1),
        height=inch(2),
        wall=inch(0.0625),
        length=inch(24)
    )

    bearing = HexBearing(
        bore=inch(0.5),
        outer_diameter=inch(1.125)
    )

The framework should support:

- Native imperial and metric input.
- A consistent internal unit system.
- Explicit unit conversion.
- Named mechanical interfaces.
- Named mounting locations.
- Parametric configurations.
- Hierarchical assemblies.
- Reusable subassemblies.
- Mirroring and duplication.
- Hardware placement.
- Automatic hole generation.
- Automatic fastener selection.
- Alignment and concentricity.
- Component replacement.
- Mechanical joints.
- Motion limits.
- Shared design parameters.
- Dependency tracking.
- Incremental regeneration.

Minimize manual coordinate calculations.

Allow agents to express mechanical design intent through named
interfaces and relationships wherever practical.

For example, an agent should eventually be able to mount a bearing
into a plate, insert a shaft through that bearing and mount a pulley
on the shaft without manually calculating every global coordinate.

## 9. Reusable Mechanical Generators

Develop higher-level parametric generators for common FRC construction
patterns.

Potential generators include:

- Rectangular swerve drivetrain.
- Crossmembers.
- Bumper assemblies.
- Motor mounts.
- Bearing mounts.
- Shaft assemblies.
- Roller assemblies.
- Belt-driven rollers.
- Chain-driven rollers.
- Belt reduction stages.
- Gear reductions.
- Pivot assemblies.
- Four-bar linkages.
- Elevator stages.
- Winch assemblies.
- Intake structures.
- Conveyor assemblies.
- Shooter assemblies.
- Hopper structures.
- Electronics panels.
- Battery trays.
- Camera mounts.

These should be composable engineering primitives with configurable
parameters.

Avoid locking future agents into predetermined robot architectures.

## 10. Mechanical Engineering Validation

Develop an automated engineering validation framework.

Treat mechanical design checks similarly to automated software tests.

The validation framework should support structured errors, warnings,
informational findings and unresolved assumptions.

Implement the following categories where practical.

### Geometry

- Invalid solids.
- Missing geometry.
- Unintended intersections.
- Floating components.
- Disconnected assemblies.
- Misaligned mounting holes.
- Non-concentric shafts.
- Incorrect bearing fits.
- Insufficient clearances.
- Duplicate components.
- Invalid wall thicknesses.
- Unsupported geometry.

### Mechanical Motion

- Joint limits.
- Mechanism travel.
- Intermediate position collisions.
- Swept volume analysis.
- Linkage singularities.
- Belt and chain interference.
- Moving wire clearance.
- Game piece travel paths.
- Stowed and deployed configurations.

### Power Transmission

- Gear ratios.
- Gear center distances.
- Gear compatibility.
- Belt pitch compatibility.
- Commercially available belt lengths.
- Belt wrap.
- Belt tensioning allowance.
- Chain lengths.
- Shaft engagement.
- Shaft retention.
- Pulley alignment.
- Bearing support.

### Mechanical Performance

- Motor operating points.
- Torque requirements.
- Mechanism speed.
- Acceleration.
- Estimated current draw.
- Gearbox loading.
- Shaft deflection.
- Shaft stress.
- Beam deflection.
- Basic structural analysis.
- Flywheel inertia.
- Elevator lifting requirements.
- Pivot torque.
- Appropriate safety factors.

### Whole Robot

- Total estimated mass.
- Mass breakdown by subsystem.
- Center of gravity.
- Center of gravity throughout mechanism travel.
- Tipping stability.
- Ground clearance.
- Battery accessibility.
- Electrical accessibility.
- Bumper removal.
- Wheel replacement.
- Mechanism replacement.
- Assembly and disassembly feasibility.
- Tool access.
- Wiring and connector clearance.

### Manufacturing

- Available manufacturing processes.
- Unsupported machining requirements.
- Drill accessibility.
- Available stock dimensions.
- Minimum material remaining around holes.
- Stock utilization.
- Commercial component availability.
- Fastener accessibility.
- 3D printer build volume.
- Printability.
- Excessive custom manufacturing complexity.

### Electrical

- Controller and motor compatibility.
- Connector compatibility.
- Wire routing.
- Wire bend radius.
- Service loops.
- Moving cable requirements.
- Estimated electrical loads.
- Current and power distribution considerations.

Each validation rule must document its assumptions and limitations.

Use appropriate numerical tolerances.

Distinguish intentional mechanical contact and interference fits
from unintended collisions.

Distinguish broad-phase approximations from exact geometric checks.

Do not present simplified engineering calculations as proof of
physical performance or safety.

A check with missing required data must never silently pass.

## 11. FRC Rule Validation

Create a season-independent rules framework with separate season
configuration packages.

Support future validation of:

- Robot weight.
- Starting dimensions.
- Frame perimeter.
- Maximum extensions.
- Height limits.
- Bumper geometry.
- Bumper coverage.
- Ground clearance.
- Legal motors.
- Legal electrical components.
- Robot construction restrictions.
- Game piece possession constraints.
- Other applicable robot rules.

Every implemented rule should identify:

- Season.
- Rule number.
- Manual revision.
- Source.
- Interpretation.
- Validation implementation.
- Known limitations.

Do not hardcode previous season rules into the core framework.

Use a previous released FRC season to demonstrate and test the
rules architecture.

Keep the 2027 configuration explicitly provisional until the
official game manual is released.

Provide a clear process for incorporating Team Updates and rule
changes throughout a season.

## 12. Visualization and Inspection

Develop a high-quality local web-based 3D CAD viewer.

Consider Three.js or an equivalent suitable technology.

The viewer should run locally on Linux, macOS and Windows.

Required capabilities:

- Orbit.
- Pan.
- Zoom.
- Orthographic projection.
- Perspective projection.
- Standard engineering views.
- Component selection.
- Assembly hierarchy.
- Hide and show components.
- Isolate components.
- Transparency.
- Section views.
- Measurement tools.
- Exploded views.
- Component metadata.
- Material visualization.
- Coordinate axes.
- Mounting interface visualization.
- Bounding boxes.
- Collision highlighting.
- Center of gravity visualization.
- Mechanism articulation.
- Joint sliders.
- Stowed and deployed configurations.
- Rule envelope overlays.
- Game piece visualization.
- Field CAD visualization.
- Automatic reload after regeneration.

Prioritize engineering usefulness, performance and visual clarity.

The viewer must also support automated headless rendering so an
AI agent can inspect its own work.

Support programmatic generation of:

- Front views.
- Rear views.
- Left and right views.
- Top and bottom views.
- Isometric views.
- Exploded views.
- Subsystem views.
- Cross-sections.
- Collision close-ups.
- Mechanism travel sequences.

Provide a structured API or CLI for requesting these outputs.

Design the viewer so a future AI agent can generate geometry,
inspect it visually, identify problems, correct the design and
repeat the process autonomously.

## 13. Simulation

Design the framework to support future integration with physics
simulation tools.

Investigate:

- MuJoCo.
- Project Chrono.
- Rapier.
- WPILib simulation.
- AdvantageScope.
- URDF.
- MJCF.

Develop an appropriate abstraction between CAD geometry,
collision geometry, mass properties, joints and simulation models.

Support future simulation of:

- Robot driving.
- Mechanism motion.
- Game piece interactions.
- Intake performance.
- Shooter performance.
- Elevator motion.
- Climbing.
- Robot stability.

Prioritize the core CAD framework before implementing extensive
physics simulation.

Do not claim realistic game piece performance without appropriate
physical parameters and validation.

## 14. Export and Manufacturing Documentation

Support generation of:

- STEP assemblies.
- Individual STEP parts.
- STL files.
- 3MF files where appropriate.
- GLB visualization models.
- DXF profiles.
- Dimensioned drawings.
- CSV bills of materials.
- JSON bills of materials.
- Cut lists.
- Drilling templates.
- Hole coordinate tables.
- Shaft machining instructions.
- 3D printing part lists.
- Assembly instructions.
- Exploded assembly diagrams.
- Fastener lists.
- Estimated cost reports.
- Estimated mass reports.
- Manufacturing process reports.
- Engineering validation reports.

Manufacturing documentation should be suitable for review by
students and mentors.

Preserve parametric Python source as the authoritative design.

Document any loss of design intent, constraints or metadata when
exporting to other CAD formats.

## 15. Performance and Scalability

The framework must be designed to support a complete FRC robot
containing potentially thousands of individual components.

Implement appropriate strategies for:

- Lazy geometry generation.
- Geometry caching.
- Reusing identical components.
- Efficient instancing.
- Incremental regeneration.
- Subassembly isolation.
- Parallel processing where safe.
- Broad-phase collision detection.
- Selective exact collision detection.
- Efficient tessellation.
- Multiple levels of detail.
- Memory management.
- Headless operation.

Avoid rebuilding the entire robot every time a single component
parameter changes.

Benchmark realistic assemblies and document performance.

The primary development environment is a high-performance Fedora
Linux system with:

- AMD Ryzen 7 9800X3D.
- 64 GB RAM.
- NVIDIA RTX 5070.

The framework must remain portable and should also run on typical
student laptops.

GPU acceleration may be used where beneficial but should not be
required for basic CAD generation.

## 16. Software Engineering Requirements

Use modern Python development practices.

Prefer:

- Python.
- Build123d.
- uv.
- Type annotations.
- Ruff.
- Pytest.
- Static type checking.
- Git.
- Structured logging.
- Reproducible dependency management.
- Automated CI.
- Machine-readable configuration files.

Select appropriate current stable versions after research.

Provide a well-structured command-line interface.

Example commands:

    frc-cad build
    frc-cad validate
    frc-cad render
    frc-cad inspect
    frc-cad viewer
    frc-cad export
    frc-cad bom
    frc-cad test
    frc-cad benchmark
    frc-cad components search
    frc-cad components verify
    frc-cad components download

Support structured JSON output for AI agent consumption.

Keep the framework, component data, team configuration, season
configuration and individual robot designs logically separated.

Avoid unnecessary complexity and excessive abstraction.

Use established libraries where appropriate.

Maintain comprehensive automated tests and regression tests.

## 17. AI Agent Integration

This is one of the most important aspects of the project.

The primary consumer of this framework will be autonomous AI coding
agents, including Codex and Claude Code.

Design the framework to make effective mechanical design possible
without requiring the agent to repeatedly rediscover how the
underlying CAD kernel works.

Create comprehensive documentation including:

- AGENTS.md.
- Architecture documentation.
- Component discovery documentation.
- API reference.
- Mechanical design guidelines.
- Team manufacturing constraints.
- Coordinate system conventions.
- Unit conventions.
- Assembly conventions.
- Validation workflows.
- Rendering workflows.
- Debugging workflows.
- Common FRC mechanism examples.
- Known limitations.
- Troubleshooting guides.

Provide reusable examples of correct mechanical construction.

Investigate whether an MCP server would provide meaningful benefits
for component discovery, geometry inspection, validation and rendering.

Do not introduce an MCP server solely for the sake of having one
if a Python API and CLI provide a better workflow.

Future agents should be able to independently:

1. Discover available components.
2. Inspect compatible components.
3. Read component specifications.
4. Generate mechanical assemblies.
5. Run engineering checks.
6. Render and inspect geometry.
7. Identify design defects.
8. Correct design defects.
9. Export completed assemblies.
10. Generate manufacturing documentation.

The framework should also support multiple agents contributing to
different robot subsystems concurrently while sharing common
dimensions and mechanical interfaces.

Design a clear subsystem interface contract to prevent independently
designed mechanisms from becoming incompatible.

## 18. Demonstration and Acceptance Testing

Do not consider a feature complete simply because its implementation
exists.

Demonstrate functionality using actual generated mechanical assemblies.

Develop progressively more complex reference projects.

### Demonstration A — Structural Assembly

- Aluminum tubing.
- Commercial gussets.
- Fasteners.
- Mounting holes.
- Manufacturing templates.
- Cut list.

### Demonstration B — Powered Roller

- REV motor.
- Compatible motor controller.
- Reduction stage.
- Half-inch hex shaft.
- Bearings.
- Pulleys.
- Belt.
- Roller.
- Retention hardware.
- Structural supports.

Validate mechanical compatibility, geometry, torque, speed,
commercial belt availability and manufacturability.

### Demonstration C — Pivoting Intake

- Driven rollers.
- Pivot mechanism.
- Actuation.
- Polycarbonate guides.
- Printed components.
- Motion limits.
- Game piece visualization.
- Full mechanism travel validation.

### Demonstration D — Complete Swerve Drivetrain

- Four SDS MK4i modules.
- Compatible permitted motors.
- Aluminum frame.
- Crossmembers.
- Bumpers.
- Battery.
- Electrical components.
- Wiring envelopes.
- Accessible mounting systems.
- Complete assembly validation.

### Demonstration E — Integrated Robot

Combine the drivetrain and a representative mechanism into a
complete robot assembly.

Use representative or previous-season geometry where appropriate.

Demonstrate:

- Full assembly generation.
- Interactive inspection.
- Mechanism motion.
- Collision detection.
- Mass estimation.
- Center of gravity calculations.
- Manufacturing reports.
- BOM generation.
- STEP export.
- Automated visual inspection.

Also create deliberately defective designs to demonstrate that the
validation framework correctly identifies mechanical errors.

Examples include:

- Misaligned bearings.
- Unsupported shafts.
- Impossible belt lengths.
- Incorrect motor mounting.
- Intersecting components.
- Inaccessible battery.
- Insufficient fastener engagement.
- Mechanism collisions during deployment.
- Manufacturing operations outside team capabilities.

## 19. Implementation Roadmap

Organize development into logical phases with independently
verifiable acceptance criteria.

Suggested phases:

Phase 0 — Research and architecture.
Phase 1 — Core geometry, units and assembly infrastructure.
Phase 2 — Component registry and manufacturer asset management.
Phase 3 — Structural components and fasteners.
Phase 4 — Motors, bearings and power transmission.
Phase 5 — Mechanical interfaces and assembly generators.
Phase 6 — Mechanical validation and engineering calculations.
Phase 7 — Interactive viewer and automated rendering.
Phase 8 — Electrical components and drivetrain integration.
Phase 9 — Manufacturing documentation and exports.
Phase 10 — Integrated demonstration robot.
Phase 11 — Performance optimization and regression testing.
Phase 12 — Simulation integration and advanced capabilities.
Phase 13 — Documentation and kickoff readiness review.

Adjust the roadmap where justified by technical dependencies.

Maintain persistent project tracking documentation so work can
continue across multiple agent sessions.

Include:

- ROADMAP.md
- PROGRESS.md
- ARCHITECTURE.md
- AGENTS.md
- RESEARCH.md
- DECISIONS.md
- KNOWN_ISSUES.md
- COMPONENT_COVERAGE.md
- VALIDATION_COVERAGE.md
- KICKOFF_READINESS.md

Track completed work, outstanding work, blocked work, assumptions,
test results and technical debt.

## 20. Definition of Kickoff Ready

The framework should be considered ready for kickoff when a new AI
agent can enter the repository with no previous conversation context
and successfully:

- Understand our team's manufacturing constraints.
- Discover available hardware.
- Generate a complete MK4i drivetrain.
- Design a new powered mechanism.
- Integrate that mechanism into the drivetrain.
- Inspect the resulting robot visually.
- Run meaningful mechanical validation.
- Iterate on detected issues.
- Generate a complete BOM.
- Generate manufacturing documentation.
- Export the robot as STEP.
- Load the robot into the interactive viewer.
- Incorporate a new season's rules and field geometry.

Clearly distinguish mandatory kickoff functionality from stretch
goals that can continue throughout the season.

## 21. Execution Instructions

Work autonomously through the project.

You are authorized to use parallel subagents for independent research,
implementation, testing and review.

Use independent reviews of completed phases to identify design flaws,
incorrect assumptions, missing functionality and engineering errors.

Resolve identified issues before marking phases complete.

Run automated tests, generate actual CAD, inspect generated renders
and verify exported geometry.

Do not rely exclusively on code review.

Do not fabricate successful validation results.

Do not implement placeholder functionality and represent it as working.

Do not silently substitute approximate geometry for verified geometry.

Do not allow missing specifications to block unrelated development.

Where information is unavailable, implement the surrounding
infrastructure, record the missing information and continue.

Make reasonable, documented and reversible architectural decisions
without requiring my approval for every detail.

Commit completed logical units of work locally to Git.

Continue progressing through the roadmap until the kickoff-critical
functionality is complete or a genuine external dependency prevents
further progress.

The final objective is to create a reliable mechanical engineering
toolkit that gives AI agents the ability to design realistic FRC
robots using the same components, tools and manufacturing capabilities
available to Team 2852.

## 22. Extended Team 2852 Hardware Inventory

The following components represent additional hardware that Team 2852
already has substantial access to.

Prioritize these components when generating mechanical designs.

Do not interpret substantial availability as unlimited quantities.
Exact inventory counts, dimensions and part numbers will be provided
later where necessary.

### Wheels and Rollers

We have a significant inventory of:

- Compliant wheels in various diameters, widths and durometers.
- Colson wheels.
- Omni wheels.
- SDS brass flywheels.
- Rollers of varying diameters, lengths and materials.
- Common wheel hubs and mounting hardware.

Implement configurable component families supporting:

- Diameter.
- Width.
- Bore configuration.
- Hub configuration.
- Durometer.
- Material.
- Mass.
- Rotational inertia.
- Compression characteristics.
- Surface properties.
- Maximum operating speed where specified.

Support mixed wheel and roller configurations on shared shafts.

Provide engineering utilities for:

- Roller surface speed.
- Game piece compression.
- Roller spacing.
- Flywheel stored energy.
- Flywheel acceleration.
- Flywheel recovery time.
- Motor acceleration under load.
- Roller contact geometry.
- Differential roller speeds.
- Estimated game piece exit velocity.

Clearly distinguish theoretical calculations from experimentally
verified performance.

### REV MAXPlanetary

We have extensive access to REV MAXPlanetary gearboxes and nearly
all associated configuration options.

Provide comprehensive support for:

- Commercially available reduction cartridges.
- Motor input adapters.
- Output configurations.
- Mounting plates.
- MAXPlanetary brake.
- Compatible shafts.
- Compatible hardware.
- Complete gearbox assemblies.

Implement a parametric MAXPlanetary configurator capable of:

- Selecting compatible reduction stages.
- Calculating total reduction.
- Determining correct cartridge ordering.
- Validating stage loading.
- Calculating physical gearbox length.
- Calculating assembled mass.
- Calculating output torque and speed.
- Generating accurate mounting interfaces.
- Selecting required assembly hardware.
- Evaluating backdrivability.
- Evaluating brake requirements and holding capacity.

Implement an automatic gearbox selection utility that can recommend
valid configurations based on desired mechanism performance.

For example, an agent should be able to specify a required output
torque, output speed, available packaging envelope and permitted motor,
and receive ranked compatible gearbox configurations.

### Power Transmission

We have a substantial inventory of:

- Timing belts in various lengths and widths.
- Timing pulleys in various tooth counts.
- Roller chains.
- Sprockets.
- Spur gears.
- Common transmission hardware.
- Half-inch hex shaft collars.

Support automatic transmission design and optimization.

Given two shaft locations and a desired reduction, the framework
should be capable of determining:

- Compatible commercially available pulley combinations.
- Compatible commercially available belt lengths.
- Required center distance.
- Required center distance adjustment.
- Belt wrap.
- Required tensioning allowance.
- Compatible chain and sprocket combinations.
- Appropriate gear combinations.
- Whether the proposed transmission fits the available envelope.

Allow the framework to recommend small adjustments to shaft locations
to accommodate existing commercial belt and chain lengths.

Prefer solutions using existing team inventory.

### Fasteners

Our primary fastener standard is 10-32 imperial hardware.

We have a substantial inventory of 10-32 bolts and nuts.

Other common imperial and metric fasteners are available.

Prefer 10-32 wherever mechanically appropriate.

Support:

- Standard clearance holes.
- Close-fit clearance holes.
- Tapped holes.
- Thread engagement calculations.
- Commercial bolt lengths.
- Washer stacks.
- Locknuts.
- Tool accessibility.
- Bolt insertion and removal clearance.
- Through-bolting.
- Appropriate spacers and crush protection for tubing.

Avoid introducing additional fastener sizes without a mechanical
or commercial justification.

Manufacturer-required fasteners take precedence over team preferences.

Generate a consolidated fastener purchasing and assembly list grouped
by diameter, thread, length and head type.

### Sensors

We have access to:

- REV Through Bore Encoders.
- Mechanical limit switches.
- Proximity sensors.
- Beam break sensors.
- Other common FRC sensors.

Include mechanical and electrical integration.

Support:

- Encoder mounting.
- Shaft compatibility.
- Sensor brackets.
- Printed sensor mounts.
- Sensor alignment.
- Beam break paths.
- Sensing envelopes.
- Trigger locations.
- Limit switch actuation geometry.
- Connector accessibility.
- Cable routing.
- Protection against game pieces and impacts.

Provide reusable sensor mounting generators.

Allow agents to define sensor requirements at the mechanism level.

For example:

- Detect when a game piece enters an intake.
- Detect when a game piece reaches a shooter.
- Detect the home position of an elevator.
- Measure the absolute position of a pivot.
- Detect a fully deployed mechanism.

The framework should assist in selecting appropriate sensor placement
and identifying mechanical interference with the sensing geometry.

### Springs, Rope and Rigging

We have access to:

- String.
- Rope.
- Constant-force springs.
- Conventional extension springs.
- Conventional compression springs.
- Other common springs.

Support parametric modeling and engineering calculations for:

- Elevator rigging.
- Continuous rigging.
- Cascade rigging.
- Winch drums.
- Rope routing.
- Pulley routing.
- Rope travel.
- Mechanical advantage.
- Spring preload.
- Spring extension.
- Spring compression.
- Counterbalancing.
- Gravity compensation.
- Spring-assisted deployment.
- Energy storage.
- Mechanism holding requirements.
- Brake integration.

Account for manufacturer-rated travel, loading, fatigue limitations,
attachment methods and appropriate safety factors.

Include checks for overextension, coil binding, interference and
uncontrolled stored-energy release where applicable.

## 23. Inventory-Aware Mechanical Design

Implement a persistent, configurable inventory management system.

The component catalog and the team's physical inventory must be
separate concepts.

A component may exist in the commercial catalog without being
physically available to Team 2852.

Support inventory states including:

- In stock, verified quantity.
- In stock, unknown quantity.
- Commonly stocked.
- Available to purchase.
- Special order.
- Unavailable.
- Prohibited.
- Unknown.

Support:

- Manufacturer.
- Part number.
- Quantity.
- Storage location.
- Condition.
- Available variants.
- Estimated replacement cost.
- Supplier.
- Lead time.
- Reserved quantities.
- Minimum desired spare quantities.

Support CSV and JSON import and export.

Design the inventory system so that it can eventually integrate with
an external team inventory management application.

Provide design optimization that considers:

1. Mechanical suitability.
2. Competition legality.
3. Reliability.
4. Manufacturing feasibility.
5. Existing inventory.
6. Additional purchasing requirements.
7. Replacement availability.
8. Cost.
9. Assembly complexity.

Generate a procurement report identifying:

- Components already available.
- Components requiring inventory confirmation.
- Components requiring purchase.
- Components with insufficient quantities.
- Recommended competition spares.
- Potential substitutions.
- Estimated additional purchasing cost.

Do not automatically purchase or reserve physical inventory.

## 24. Manufacturing Assistance and Jig Generation

This is a high-priority capability of the framework.

Team 2852 has limited precision machining capabilities but extensive
access to 3D printers.

Leverage additive manufacturing to make traditionally difficult
manufacturing operations accessible, repeatable and accurate for
students using common workshop tools.

### Automatic Drill Guide Generation

Implement a parametric drill guide generator capable of deriving
manufacturing fixtures directly from designed components.

For example, given a 1 x 2-inch aluminum tube containing several
mounting holes, automatically generate a printable drill guide that
fits over the tube and positions the required holes.

Support:

- Slip-on tube drill guides.
- Clip-on drill guides.
- End-referenced drill guides.
- Corner-referenced drill guides.
- Multi-face drill guides.
- Through-hole alignment guides.
- Repeating hole patterns.
- Mirrored left and right components.
- Bearing mounting patterns.
- Motor mounting patterns.
- Gusset mounting patterns.
- Encoder mounting patterns.
- Sensor mounting patterns.
- Shaft drilling fixtures.

Consider:

- Configurable printer tolerances.
- Stock dimensional variation.
- Tube corner radii.
- Positive mechanical registration.
- Clamping locations.
- Drill accessibility.
- Chip evacuation.
- Drill breakthrough clearance.
- Replaceable commercial drill bushings.
- Pilot hole requirements.
- Guide wear.
- Print orientation.
- Fixture strength.
- Printer build volume.
- Repeatable positioning.

Prefer commercial hardened drill bushings for repeated use and
precision applications.

Do not rely on printed plastic holes to provide precision drill
guidance where wear, heat or dimensional accuracy would compromise
the result.

Generate appropriate workholding recommendations.

### Additional Manufacturing Fixtures

Support automatic generation of:

- Tube cutting templates.
- Angled cut marking guides.
- Hole transfer templates.
- Center punch templates.
- Shaft drilling fixtures.
- Shaft cutting measurement fixtures.
- Bearing installation tools.
- Gearbox alignment fixtures.
- Roller spacing fixtures.
- Pulley alignment fixtures.
- Chain alignment fixtures.
- Belt alignment fixtures.
- Assembly positioning fixtures.
- Sensor alignment fixtures.
- Camera angle fixtures.
- Frame squaring fixtures.
- Repetitive assembly jigs.
- Polycarbonate cutting templates.

Evaluate each fixture for actual manufacturing usefulness.

Do not generate unnecessary fixtures for operations that are already
simple and reliable.

### Manufacturing Documentation

For each custom manufactured component, generate a manufacturing
package containing where applicable:

- Unique part identifier.
- Part name.
- Revision.
- Required raw material.
- Raw material dimensions.
- Cut length.
- Required tools.
- Required drill sizes.
- Required taps.
- Manufacturing sequence.
- Dimensioned drawings.
- Hole coordinate tables.
- Printable drill guides.
- Printable marking templates.
- Printable assembly fixtures.
- Inspection dimensions.
- Manufacturing tolerances.
- Finished part reference image.
- Estimated manufacturing time.
- Relevant workshop safety considerations.

Generate 1:1 printable PDF templates where appropriate.

Include dimensional calibration references to verify printer scaling.

Automatically regenerate affected manufacturing documentation and
fixtures when the underlying component changes.

### Student-Friendly Manufacturing Packages

Design the manufacturing output so a student can be assigned a part
without needing to navigate the entire robot CAD assembly.

For example:

    Part: INT-003
    Name: Left Intake Support
    Material: 1 x 2 Aluminum Tube
    Quantity: 1

    Required Files:
    - Dimensioned drawing
    - Drill guide STL
    - Cut template PDF
    - Inspection checklist
    - Finished component reference image

Include visual instructions showing:

- Which face is being machined.
- Where measurements originate.
- How the fixture attaches.
- How the component is oriented.
- Which holes require drilling.
- Which holes require tapping.
- How the completed component should appear.
- How to verify the completed component.

Support QR codes linking manufactured components and fixtures to
their corresponding digital manufacturing documentation.

### Fixture Validation

Automatically verify generated fixtures against the source geometry.

Check:

- Fixture fit and clearance.
- Correct hole positioning.
- Correct hole orientation.
- Adequate material surrounding guide holes.
- Drill path interference.
- Clamping accessibility.
- Installation and removal.
- Printer build volume.
- Manufacturing tolerance accumulation.
- Revision compatibility.

Include automated regression tests that verify fixture geometry
continues to match the corresponding manufactured part after
parametric design changes.

## 25. Updated Implementation Priorities

Elevate the following capabilities to kickoff-critical functionality:

- Inventory-aware commercial component selection.
- MAXPlanetary configuration.
- Automatic belt and pulley selection.
- Automatic fastener selection.
- Parametric roller assemblies.
- Drill guide generation.
- Manufacturing template generation.
- Student-friendly manufacturing packages.

These capabilities are particularly valuable to Team 2852 and should
be implemented before advanced physics simulation, elaborate rendering
features or nonessential visualization functionality.
