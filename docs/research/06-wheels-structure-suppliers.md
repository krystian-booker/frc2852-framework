# Wheels, rollers, structure and suppliers

Research date: 2026-12-25. Machine-readable data for every part: [`src/frccad/catalog/data/wheels-structure.yaml`](../../src/frccad/catalog/data/wheels-structure.yaml).

## Summary

**One hole grid covers most of the robot.** REV and WCP both sell aluminium tube with #10 clearance holes on a 0.5 in pitch. A 3/16 in rivet fits the same hole. A plate, gusset or bearing block drawn on this grid works with either brand. This should be the framework's default.

**REV is the best source for CAD.** REV has direct STEP and drawing links for almost every part, and its shop pages can be read by a script. WCP and Thrifty Bot have open documentation sites, but their shops block automated reading. AndyMark, SDS, VEX and Studica block it too, so their values here are marked provisional.

**REV also has a Canadian store.** It charges Canadian dollars and ships from a warehouse near Mississauga, Ontario.

**Product pages are sometimes wrong about size.** REV lists its flat gussets as 3 mm thick, but the drawing and the CAD both say 2.5 mm. REV lists 1.00 in for a compliant wheel that is drawn at 0.94 in. Use the drawing or the CAD for geometry, not the shop page.

**Only one wheel family has a published speed limit.** Thrifty Bot rates its solid urethane wheels to 10,000 to 12,000 RPM. No supplier publishes how hard you must press a compliant wheel to squash it. The framework should ask for a test value instead of guessing.

**The team can build this without a CNC machine.** Pre-punched tube, tube plugs, bearing blocks and gussets need only a saw and a drill. WCP and Thrifty Bot both give 3D-printable drill jigs.

## 1. Structure

### 1.1 Rectangular tube

REV MAXTube 2 x 1 in is the best documented tube. It is 6061 aluminium, 47 in long ([product page](https://www.revrobotics.com/MAXTube-2x1/)).

| Part number | Wall | Holes | Mass (47 in) |
|---|---|---|---|
| REV-21-2161 | light, 0.04 in | none | 609 g |
| REV-21-2289 | light, 0.04 in | grid | 578 g |
| REV-21-2162 | 0.125 in wide faces, 0.04 in narrow faces | none | 1100 g |
| REV-21-3552 | 1/16 in | grid | 690 g |
| REV-21-3555 | 1/8 in | grid | 1314 g |
| REV-21-3586 | 3/16 in | grid | 1873 g |
| REV-21-2163 to 2185 | light | MAX Pattern, 3 to 47 in | 55 to 762 g |
| REV-21-3558 to 3580 | 1/8 in | MAX Pattern, 3 to 47 in | 75 to 1069 g |

Hole layout of the grid tube, from the [1/8 in wall drawing](https://revrobotics.com/content/docs/REV-21-3555-DR.pdf) and confirmed by measuring the [STEP file](https://revrobotics.com/content/cad/REV-21-3555.STEP):

- Hole diameter is 0.1969 in (5.0 mm).
- Pitch is 0.5 in. The first hole is 0.5 in from the end.
- The 2 in face has 3 rows, at 0.5, 1.0 and 1.5 in from the edge (279 holes).
- The 1 in face has 1 row on the centre line (93 holes).
- The inside is 1.75 x 0.75 in for 1/8 in wall, and [1.88 x 0.88 in](https://revrobotics.com/content/docs/REV-21-3552-DR.pdf) for 1/16 in wall.
- The CAD has sharp outside corners. The radius of the real tube is unknown.

**Cutting rule (calculated from this layout).** If you cut the tube to a multiple of 0.5 in, the last full hole is 0.5 in from the new end, so tube plugs line up. The saw also passes through the middle of a row of holes and leaves half-round notches in the end. If you cut at a quarter-inch offset, the end is clean but a tube plug no longer lines up.

**MAX Pattern.** This is a large splined hole repeated every 2 in, with a row of three #10 holes between each one. I measured the spline at 1.126 in minor and 1.391 in major diameter on [REV-21-3558](https://revrobotics.com/content/cad/REV-21-3558.STEP). Each row of #10 holes is 1.0 in from the spline centre along the tube. The three holes are at -0.5, 0 and +0.5 in across it.

Other tubes:

- REV [1 x 1 in](https://www.revrobotics.com/MAXTube-1x1/): REV-21-2160 (light), 3540 (1/16), 3543 (1/8). REV [2 x 2 in](https://www.revrobotics.com/MAXTube-2x2/): REV-21-3286, 3287, 3288, all 1/8 in wall.
- WCP [punched tube](https://docs.wcproducts.com/welcome/frc-build-system/systems-structure/framing-and-material): 6061-T6, 47 in, 0.5 in pitch, #10 clearance, walls 0.0625, 0.09375 and 0.125 in. WCP also sells punched angle (1 x 1, 2 x 2) and C-channel (1 x 1 x 1, 1 x 2 x 1), all 0.090 in thick.
- Thrifty Bot [box extrusion](https://www.thethriftybot.com/products/thrifty-box-extrusion): 47 in, 0.125 or 0.080 in wall, 5 mm holes on 0.5 in (provisional).
- VEX VersaFrame: [59 in lengths, 0.040 and 0.100 in wall](https://www.idesignsol.com/pre-drilled-tube-stock-all-faces) (provisional, from a reseller). I could not read a VEX page.

FRCDesign.org recommends [1/8 in wall for the outer frame of a drivetrain](https://frcdesign.org/design-handbook/structure/materials/), because of collisions.

### 1.2 Gussets and brackets

REV [1in Brackets](https://www.revrobotics.com/1in-Brackets/) come in 25 shapes: 30, 45, 60, 90, 120, 135, 150 and 180 degrees, T, and 3-4-5 triangles.

- Thickness is **2.5 mm (0.10 in)** on the [drawing](https://www.revrobotics.com/content/docs/REV-21-2296-DR.pdf) and 0.0984 in in the [STEP file](https://revrobotics.com/content/cad/REV-21-2296.STEP).
- The 90 degree bracket (REV-21-2296) has 15 holes and fits in 2.74 x 2.74 in.
- The [T bracket](https://www.revrobotics.com/content/docs/REV-21-2329-DR.pdf) (REV-21-2329) has 17 holes and is 3.48 x 2.74 in.
- Hole centres are 0.24 in from the outside edge. Full hole coordinates are in the YAML file.

WCP [flat gussets](https://docs.wcproducts.com/welcome/frc-build-system/systems-structure/framing-and-material) use the same grid and are [0.098 in thick](https://docs.wcproducts.com/welcome/frc-build-system/systems-structure/motion-systems), which is also 2.5 mm.

**Watch out:** Thrifty Bot gussets come in two versions. One has 0.163 in holes for 5/32 in rivets and does not fit a #10 bolt. The other has [5 mm holes](https://www.thethriftybot.com/products/qty-8-aluminum-l-gussets-5mm-hole-size) (provisional).

FRCDesign.org says a riveted joint [should include at least one bolt](https://frcdesign.org/design-handbook/structure/fasteners/), because rivets loosen and are weak in shear.

### 1.3 Tube plugs and crush blocks

A tube plug fills the end of a tube and gives it threaded holes, so two tubes can be bolted together with no gusset.

- REV [MAXTube Endcaps](https://www.revrobotics.com/MAXTube-Endcaps/) have one part number per wall size. The 2 x 1 x 1/8 plug [REV-21-3613](https://revrobotics.com/content/cad/REV-21-3613.STEP) measures 1.740 x 0.740 in, so it has about 0.005 in clearance per side.
- WCP [tube plugs](https://docs.wcproducts.com/welcome/system-and-structure/tube-plugs/general-info/individual-components): WCP-2067, 2068 and 2069 for 2 x 1 tube with 0.125, 0.09375 and 0.0625 in wall.
- On WCP plugs the side holes are [0.5 in from the tube end and 0.5 in apart](https://docs.wcproducts.com/welcome/system-and-structure/tube-plugs/overview-and-features/basic-features). This matches the punched grid.
- WCP gives [STEP files for drill guides](https://docs.wcproducts.com/welcome/system-and-structure/tube-plugs/general-info/drilling-guides). I measured the 2 x 1 guide: its bushing holes are 0.375 in and 0.5 in apart.

A crush block stops thin tube from buckling when you tighten a bolt through it. FRCDesign.org says to [3D print them with 4 to 6 walls](https://frcdesign.org/design-handbook/structure/structure/). REV sells them as [Internal Supports](https://www.revrobotics.com/maxtube-internal-supports/) in packs of 30.

### 1.4 Sheet

| Material | Thickness and size | Source |
|---|---|---|
| Polycarbonate | 1/8 and 1/4 in, 24 x 48 in | [WCP](https://docs.wcproducts.com/welcome/frc-build-system/systems-structure/framing-and-material) |
| Tinted polycarbonate | 1/32 and 1/16 in, 36 x 48 in | WCP, same page |
| Polycarbonate with 1/2 in grid | 3 mm, 47 x 23 in, REV-21-3410 | [REV](https://www.revrobotics.com/Polycarbonate-Sheets/) |
| SRPP | 0.10 and 0.20 in, 47 x 23 in, REV-21-3098 and 3095 | [REV](https://www.revrobotics.com/MAXComposite-Sheets/) |
| Aluminium | 5052-H32 1/16 and 3/32 in; 6061-T6 1/16 to 1/4 in | WCP, same page |
| HDPE | 1/4 and 1/2 in, 24 x 48 in | WCP, same page |

REV-21-3410 is useful here. It is polycarbonate that already has a grid of #10 holes, so a plate needs only a saw. SRPP can be cut with a table saw, bandsaw or jigsaw, and a [4 mm hole lets a 10-32 screw cut its own thread](https://www.revrobotics.com/MAXComposite-Sheets/).

Sheet sold as 1/4 in polycarbonate [can really be 6 mm](https://frcdesign.org/design-handbook/structure/materials/). Most threadlockers crack polycarbonate.

### 1.5 Hardware

- Rivets: REV-29-2971 grips 0.126 to 0.250 in, REV-29-2972 grips 0.251 to 0.375 in ([REV](https://www.revrobotics.com/3/16in-Rivets/)).
- A REV gusset on 1/8 in tube is 0.098 + 0.125 = 0.223 in, so it needs REV-29-2971. On 1/16 in tube it is 0.161 in, which is the same rivet (calculated).
- Standoffs: 10-32, 3/8 in hex, 0.75 to 8 in long ([REV, 15 part numbers](https://www.revrobotics.com/10-32-Standoffs/)). WCP sells [2 to 8 in](https://docs.wcproducts.com/welcome/frc-build-system/hardware-and-tools/hardware).
- [Nut strips](https://www.revrobotics.com/3-8in-nut-strips/): 3/8 in square bar with 10-32 holes every 0.5 in. They join two plates at a right angle, so no bent bracket is needed.

## 2. Wheels

### 2.1 Compliant wheels

| Family | Diameter x width (in) | Bore | Hardness | Mass |
|---|---|---|---|---|
| REV 2 in hex: REV-21-2029, 2030, 2031 | 2 x 0.50 (tread 0.44) | 1/2 in hex | 30A, 40A, 60A | 18 g |
| REV 2 in: REV-21-6555 | 2 x 0.44 | MAXSpline, stretch fit | 30A | 13 g |
| REV 3 in: REV-21-2452, 2456 | 3 x 0.94 | MAXSpline | 30A, 40A | 84 g |
| REV 4 in: REV-21-2453, 2457 | 4 x 0.94 | MAXSpline | 30A, 40A | 128 g |
| Thrifty Bot 2 in: TTB-0032, 0372 | 2 x 0.50 | 0.374 in hex, stretches | 30A, 60A | 0.038 lb |
| Thrifty Bot 3 in: TTB-0066, 0376 | 3 x 1.00 | 0.507 in hex | 30A, 60A | 0.106 lb |
| Thrifty Bot 4 in: TTB-0057, 0377 | 4 x 1.00 | 0.507 in hex | 30A, 60A | 0.21 lb |
| WCP Flex Wheels | 1.625 to 4, width 0.5 or 1 | hex, or stretch over 1-1/4 in tube | 30A, 45A, 60A | unknown |
| AndyMark (partial, provisional) | 2, 2.25, 3, 4 | 3/8 hex, 1/2 hex, 5 mm hex, nub | 35A, 40A, 50A, 60A | unknown |

Sources: [REV page](https://www.revrobotics.com/ION-Compliant-Wheels/), [REV drawing](https://www.revrobotics.com/content/docs/Compliant-Wheels-MAXSpline-DR.pdf), [Thrifty Bot drawings](https://docs.thethriftybot.com/mechanical/wheels-and-tread/latest/squish-wheels--cad-and-drawings), [WCP](https://docs.wcproducts.com/welcome/frc-build-system/wheels-and-hubs/roller-and-shooter-systems), [AndyMark](https://www.andymark.com/products/4-in-compliant-wheels). Thrifty Bot masses are printed for the 30A wheels.

Limits the makers state:

- Thrifty Bot says squish wheels are [not for flywheel shooters or high torque](https://docs.thethriftybot.com/mechanical/wheels-and-tread/latest/overview). They change shape at high speed, and the 2 in wheel can skip on the hex.
- REV recommends its compliant wheels [for intakes and shooters, but not for drivetrains](https://docs.revrobotics.com/ion-build/motion/wheels/compliant). It gives no speed limit.

### 2.2 Shooter wheels and flywheels

| Part | Size (in) | Mass | Inertia | Bore and bolts |
|---|---|---|---|---|
| Thrifty Bot solid 3 in (TTB-0334, 0367) | 3 x 1.00 | 0.14 lb | unknown | 0.503 in hex; six 0.204 in holes on a **1.875 in** circle |
| Thrifty Bot mass disc kit (TTB-0336) | two discs 2.373 x 0.250 | adds 0.39 lb | unknown | six 0.196 in holes on a 1.875 in circle |
| WCP stainless flywheel | 4 x 0.5 | 0.98 lb | 2.7 lb in² (7.9e-4 kg m²) | triangular bore for 1/2 in hex |
| SDS brass flywheel (provisional) | 3.95 x 0.75 | 1.54 lb | 4.0 lb in² (1.17e-3 kg m²) | triangular bore for 1/2 in hex; bolt circle unknown |

Sources: [Thrifty Bot drawings](https://docs.thethriftybot.com/mechanical/wheels-and-tread/latest/solid-urethane-wheels--cad-and-drawings), [WCP](https://docs.wcproducts.com/welcome/frc-build-system/wheels-and-hubs/roller-and-shooter-systems), [SDS](https://www.swervedrivespecialties.com/products/4-inch-brass-flywheel). The 0.39 lb is the assembled mass (0.53 lb) minus the wheel. SI inertia values are converted.

The SDS numbers came from a search result, because the shop blocks scripts. They pass one check: a plain disc of that mass and size would be 3.0 lb in², and the listed 4.0 means more mass near the rim. The team owns these flywheels, so measure one.

Solid urethane wheels are [rated up to 10,000 to 12,000 RPM](https://docs.thethriftybot.com/mechanical/wheels-and-tread/latest/solid-urethane-wheels--overview) in 1, 2, 3 and 4 in sizes. They are not for drivetrains.

AndyMark Stealth wheels also list six holes on a [1.875 in circle](https://www.andymark.com/product-p/am-2647.htm), but with 0.16 in holes on the 3/8 in hex version (provisional).

### 2.3 Drive, omni and Colson wheels

- REV [traction wheels](https://www.revrobotics.com/ION-Traction-Wheels/): 2 to 6 in (REV-21-2422, 2423, 3280, 2425, 2426), 32 to 340 g. The 4 in V2 has six #10 holes on a [2.0 in circle](https://revrobotics.com/content/cad/REV-21-3280.STEP) (measured) and is [1.44 in wide](https://www.revrobotics.com/content/docs/REV-21-3280-DR.PDF).
- REV [omni wheels](https://www.revrobotics.com/ION-Omni-Wheels/): REV-21-2472 to 2476, 2 to 6 in, 39 to 490 g. REV [grip wheels](https://www.revrobotics.com/ION-Grip-Wheels/): 15 part numbers, 1 to 6 in.
- Colson Performa: [1-5/8 to 8 in diameter, 7/8 to 2 in tread](https://www.colsongroup.com/performa/). WCP sells [3 in with a 0.4375 in bore, and 4, 5 and 6 in with a 1.1875 in bore](https://docs.wcproducts.com/welcome/frc-build-system/wheels-and-hubs/traction-wheels). The larger sizes need a WCP live hub (hex) or dead hub (free spinning).
- Thrifty Bot [TPU tread](https://docs.thethriftybot.com/mechanical/wheels-and-tread/latest/tread--overview) TTB-0315 fits 4 in swerve wheels, including the MK4i.

### 2.4 Hubs

REV wheels above 2 in use a MAXSpline bore. To drive one from 1/2 in hex, use one of these:

- [MAXHub](https://www.revrobotics.com/MAXHubs/) aluminium, REV-21-2037: 1.375 in outside, 0.344 in wide. It has six holes on a [1.0 in circle](https://revrobotics.com/content/cad/REV-21-2037.STEP): five #10 clearance and [one tapped 10-32](https://www.revrobotics.com/content/docs/REV-21-2037-DR.pdf).
- [Hub Adapters](https://www.revrobotics.com/ION-Hub-Adapters/) REV-21-6535, 6536 and 6537: 0.75, 1.01 and 1.5 in wide.

## 3. Rollers

A roller is a tube with a hub or bearing in each end. Three inside diameters repeat across brands: 5/8, 7/8 and 1-1/8 in.

| Tube | Inside x outside (in) | Length |
|---|---|---|
| WCP aluminium | 0.625 x 0.75, 0.875 x 1, 1.125 x 1.25, 2.375 x 2.5 | 47 in |
| WCP polycarbonate, 1/16 wall | outside 1.25, 1.5, 2, 2.5, 3 | 47 in |
| WCP polycarbonate, 1/8 wall | outside 0.875 to 1.5 | 47 in |
| WCP carbon fibre | inside 0.55, 0.875, 1.125, 1.875, 2.375, 2.875 | unknown |
| Thrifty Bot polycarbonate TTB-0331 | 1.125 x 1.25 | 36 in |
| REV dead axle tube REV-21-2510 | 0.625 x 0.75 | 36 in |

Sources: [WCP](https://docs.wcproducts.com/welcome/frc-build-system/systems-structure/framing-and-material), [Thrifty Bot drawings](https://docs.thethriftybot.com/mechanical/thrifty-roller-kit/latest/overview--drawings), [REV](https://www.revrobotics.com/rev-21-2510/).

- **Thrifty Bot roller hubs** have a 1.123 in plug, so they fit any 1.125 in tube, including the WCP aluminium one. TTB-0097 is driven by hex. TTB-0098 spins on a fixed axle and has a belt pulley. Both use 10-32 radial screws.
- **WCP stub rollers** ([parts list](https://docs.wcproducts.com/welcome/system-and-structure/wcp-stub-rollers/general-info/individual-components)) let you remove a roller without pulling out a long shaft.
- **Grip:** WCP silicone tube is [45A, 1/16 in wall, 0.25 to 2.5 in outside](https://docs.wcproducts.com/welcome/frc-build-system/wheels-and-hubs/roller-and-shooter-systems). WCP also sells Cat Tongue grip tape.
- **Flat belt:** Thrifty Bot TTB-0090 is 2.0 in wide and 0.063 in thick. Its minimum pulley is [0.75 in](https://docs.thethriftybot.com/mechanical/thrifty-roller-kit/latest/overview--drawings). Cut it [3 % short](https://docs.thethriftybot.com/mechanical/thrifty-roller-kit/latest/assembly-instructions--crowned-roller-pulleys-and-polybelt-assembly) for tension.
- **Round belt:** REV 6 mm belt is cut about [8 % short](https://www.revrobotics.com/ion-round-belt-system/) before welding.

Design rule from FRCDesign.org: intake surface speed should be [at least twice the robot's top speed](https://frcdesign.org/learning-course/stage2/2c/intake-golden-rules/).

## 4. Linear motion

### 4.1 Elevator bearing blocks

| Block | Gap between stages | Tube | Notes |
|---|---|---|---|
| REV Clamping, REV-21-2636 | [0.5 in](https://www.revrobotics.com/Elevator-Bearing-Blocks/) | any REV wall | Clamps anywhere on a 1 in face; 33 g each |
| REV MAXLift End-mount, REV-21-2618 | [0.25 in](https://www.revrobotics.com/MAXLift-Bearing-Blocks/) | uses endcaps | 0.22 in clearance for screw heads |
| REV MAXLift Face-mount, REV-21-2634 | 0.25 in | open tube ends | same page |
| WCP corner, WCP-1810 and WCP-2072 | shown only in pictures | takes tube plugs | [parts list](https://docs.wcproducts.com/welcome/system-and-structure/elevator-bearing-blocks/general-info/individual-components) |
| WCP inline, WCP-0199 | changes with bearing size | [1/16 in wall only](https://docs.wcproducts.com/welcome/system-and-structure/elevator-bearing-blocks/general-info/configurations) | 1/2, 5/8 or 3/4 in bearings |

No maker publishes a load rating in pounds for these blocks.

### 4.2 Kits

- **WCP GreyT cascade elevator:** WCP-0583 (single stage) and WCP-0589 (extra stage). The carriage must be [at least 8 in wide](https://docs.wcproducts.com/welcome/greyt/greyt-elevator-cascade/overview-and-features/general-specs). Light ratios are for [up to 45 lb, heavy ratios for about 155 lb](https://docs.wcproducts.com/welcome/greyt/greyt-elevator-cascade/general-info/gearbox-selection/ratio-options). For hanging, WCP says to use only the first stage, because the string on the others may slip or snap.
- **WCP GreyT telescope:** four stage kits, WCP-0418 to WCP-0421. Each tube is limited to [roughly 40 in](https://docs.wcproducts.com/welcome/greyt/greyt-telescope/overview-and-features/stage-tube-lengths) by its springs.
- **Thrifty Bot telescoping tube kit:** 2 x 2, 1.5 x 1.5 and 1 x 1 in tube. It works [only with 1/16 in wall](https://docs.thethriftybot.com/mechanical/telescoping-tube-kit/latest/assembly--general-instructions) and gives roughly 36 in of travel per stage. It needs only a saw, a drill and printed jigs.
- **REV linear actuator, REV-21-2735:** [12 in stroke, 12 mm of travel per turn, 150 lb dynamic load](https://www.revrobotics.com/rev-21-2735/). It can be pushed back, so it does not hold a load with the power off.
- **WCP gear rack:** [35.5 in long, 0.125 in thick, #10 holes every 1.0 in](https://docs.wcproducts.com/welcome/system-and-structure/gear-rack/general-info/specifications), in 10 DP (WCP-0543) and 20 DP. Racks can be stacked for width or length.

### 4.3 Springs and rope

| Part | Strength | Size |
|---|---|---|
| Thrifty Bot spring TTB-TUBE-003 | [5.94 lb constant](https://docs.thethriftybot.com/mechanical/telescoping-tube-kit/latest/overview--drawings) | 0.75 in wide, 1.19 in outside, 0.196 in end hole |
| Thrifty Bot spring ELEV-SPRING-002 (provisional) | [16.5 lb constant](https://www.thethriftybot.com/products/constant-force-spring-16-5-lbs-50-inch-travel) | 1.25 in wide, 1.9 in outside |
| REV cord REV-41-1162 | [300 lb+](https://www.revrobotics.com/UHMWPE-Cords/) | 1.2 mm x 10 m |
| REV cord REV-29-1244 | [1500 lb+](https://www.revrobotics.com/UHMWPE-Cords/) | 3 mm x 10 m |
| Thrifty Bot Dyneema TTB-0056 | unknown | 1/8 in x 25 ft |

**Knots and tight bends waste rope strength.**

- US Sailing says a knot keeps only [40 to 50 %](https://www.ussailing.org/wp-content/uploads/2018/01/Dyneema-Spectra-Lifeline-Revision-Jan-2014.pdf) of the strength of this rope, and a splice keeps 90 to 100 %.
- The RYA says a simple overhand knot can cost [as much as 80 %](https://www.rya.org.uk/knowledge/safety/look-after-yourself/hmpe-rope).
- The RYA says a pulley or drum needs a diameter at least 8 times the rope diameter to keep full strength. At 2 times, about 65 % is left.

Example (calculated): 3 mm rope needs a 24 mm (0.94 in) drum. Winding it straight onto 1/2 in hex is a ratio of about 4, so some strength is lost.

I found no gas spring from an FRC supplier.

## 5. Bumpers and swerve corners

- Thrifty Bot's [corner stud kit](https://docs.thethriftybot.com/mechanical/bumper-kit/latest/overview) fits the SDS MK4i, MK4n and MK4c, but not the MK4. It uses a 1/4-20 stud and a 2 in standoff.
- With that system, [frame width and length must be a multiple of 0.5 in](https://docs.thethriftybot.com/mechanical/bumper-kit/latest/assembly--pre-assembly-steps), so the module holes line up with punched tube. The wood is 3/4 in thick and 4.5 in tall.
- The bracket slot is [0.719 in, for 23/32 in or 18 mm plywood](https://docs.thethriftybot.com/mechanical/bumper-kit/latest/overview--drawings). The bracket also acts as a drill guide.
- WCP [cone bumper mounts](https://docs.wcproducts.com/welcome/system-and-structure/cone-bumper-mount/general-info/specifications) hold the bracket 0.125 in outside the frame.
- Foam: Thrifty Bot's [test report](https://docs.thethriftybot.com/mechanical/bumper-kit/latest/overview--bumper-foam-testing) gives average deceleration of 148 G for a pool noodle, 85 G for 3 lb cross-linked PE and 75 G for 6 lb EVA. Lower is better. It advises against plain PE foam. Thrifty Bot sells the foam, so this is not an independent test.

Check bumper sizes against the current game manual. This page does not cover the rules.

## 6. Suppliers in Canada

| Supplier | What I found | Status |
|---|---|---|
| REV Robotics Canada | [revrobotics.ca](https://www.revrobotics.ca/MAXTube-2x1/) has prices in CAD | read directly |
| Studica (Ontario) | [Sells AndyMark in Canada](https://www.studica.com/blog/andymark-distributor-canada/) | provisional; the page is old and the shop blocks scripts |
| WCP, Thrifty Bot, SDS, AndyMark direct | Canadian shipping terms not confirmed | unknown |

REV Canada [shipping policy](https://www.revrobotics.ca/shipping-policies/):

- Orders ship from a warehouse near Mississauga, Ontario, and only to addresses in Canada.
- Orders placed after 12 PM, or on a weekend or holiday, are processed the next business day.
- In busy periods, standard orders may take up to 3 business days before they ship.
- Delivery is by FedEx, with 2 Day and Overnight options. Transit times are not guaranteed. It does not ship to P.O. boxes.
- [The store is closed 25 to 28 December 2026](https://www.revrobotics.ca/) and reopens on 29 December.

Prices on 2026-12-25 (range means cheapest to dearest option):

| Product | USD | CAD |
|---|---|---|
| MAXTube 2 x 1 | 4.00 to 50.75 | 5.60 to 71.05 |
| MAXTube 1 x 1 | 24.25 | 30.80 to 46.20 |
| MAXTube 2 x 2 | 55.00 to 59.50 | 77.00 to 83.30 |
| 1in Brackets | 3.50 to 11.00 | 4.90 to 15.40 |
| MAXTube Endcaps | 5.50 to 7.75 | 7.70 to 10.85 |
| Clamping elevator blocks, 2-pack | 21.75 | 30.45 |
| Compliant wheels | 6.50 to 30.00 | 9.10 to 49.00 |

Most CAD prices are 1.40 times the USD price, but not all. The 1 x 1 tube, grip wheels, traction wheels and plates differ. Read the CAD price; do not convert it.

## Implications for the framework

1. **Make the 0.5 in grid a core type.** Give it a 0.1969 in hole, a 0.5 in pitch and a 0.5 in end offset. Tubes, gussets, plugs and bearing blocks should all snap to it.
2. **Check every tube cut.** A length that is a multiple of 0.5 in keeps plug holes aligned but saws through holes. Warn about it, and flag lengths over 47 in.
3. **Tie frame size to the grid.** With MK4i modules and punched tube, reject frame sizes that are not a multiple of 0.5 in.
4. **Rank sources in the part library.** Trust a drawing first, then CAD, then the product page. Store all three when they disagree. The 2.5 mm gusset would have been wrong by 0.5 mm if we had used the page.
5. **Check CAD against published mass.** Volume times density should be close to the listed mass. This check settled the 2.5 mm gusset question.
6. **Pick rivets by grip.** Add up the layers and choose the part number. Require at least one bolt in each riveted joint.
7. **Check wheel choices.** Block compliant wheels in drivetrains. Warn when one is used in a flywheel, because the makers disagree. Warn when any fast wheel has no published speed limit.
8. **Ask for compression as a test result.** No maker publishes it. Store it as `estimated` until the team measures it.
9. **Model hub stacks as assemblies.** A REV MAXSpline wheel on 1/2 in hex needs a MAXHub or an adapter, plus screws and spacers. Check the total width.
10. **Lower rope strength for knots and small drums.** Start with 40 % for a knot, and warn below a drum ratio of 8.
11. **Check wall thickness on telescopes and WCP-0199.** Both need 1/16 in wall.
12. **Prefer no-machining joints.** Offer plugs, nut strips, punched angle and gussets before any custom bracket.
13. **Do not fetch blocked shops.** Keep AndyMark, SDS, WCP and Thrifty Bot shop data in files that a person updates.
14. **Store both currencies**, with the date each was read.

## Conflicts between sources

| Item | Source A | Source B | Which to trust |
|---|---|---|---|
| REV gusset thickness | page: 3 mm | drawing: 2.5 mm; CAD: 0.0984 in | 2.5 mm. The CAD volume gives about 21.5 g at 2.5 mm and 26 g at 3 mm (calculated with 2.68 g/cm3 for 5052); the page lists 22 g |
| REV 3 and 4 in compliant width | page: 1.00 in | drawing: 0.94 in; CAD: 0.945 in | drawing |
| REV 4 in traction width | page: 1.50 in | drawing: 1.44 in; CAD: 1.445 in | drawing |
| REV compliant "medium" hardness | page: 40A | drawing: 45A | unclear; treat as 40A to 45A |
| REV traction "hard" hardness | page: 60A | [2022 drawing](https://www.revrobotics.com/content/docs/Grip-Wheels-Large-MAXSpline-DR.pdf): 75A | unclear; the page is probably newer |
| REV 2 in MAXSpline grip width | page: 1.00 in | [REV docs](https://docs.revrobotics.com/ion-build/motion/wheels/grip): 0.50 in | page, until measured |
| REV 6 in flap wheel | option name: 2 flaps | [specification](https://www.revrobotics.com/ion-flap-wheels/): 6 flaps, 6.25 in | specification |
| Compliant wheels in shooters | REV: recommended | Thrifty Bot: do not use, they change shape at speed | Thrifty Bot for its own wheels; test any other at full speed behind a guard |
| REV 1 x 1 tube size | page: 24.5 mm | same page: 1 in (25.4 mm) | 1 in |
| WCP polycarbonate | text: 0.5 and 1.5 mm, 3 x 6 ft | table: 1/32 to 1/4 in | table |
| WCP 20 DP rack | heading: 20 DP | drawing below it: labelled 10 DP | neither for height; ask WCP |
| Thrifty Bot roller tube | text: 1.125 in outside | drawing: 1.125 inside, 1.250 outside | drawing |
| Thrifty Bot 16.5 lb spring travel | 50 in | 48 in | 48 in, the safer value |

## Unknown / could not verify

- **SDS brass flywheel:** bolt circle, speed limit and STEP file. All its values are provisional.
- **Speed limits** for every wheel except Thrifty Bot solid urethane.
- **Compression or stiffness** for every compliant wheel and foam roller.
- **Outside corner radius** of every tube.
- **WCP stage gaps** in numbers. They appear only inside pictures.
- **WCP part numbers, prices and masses** for tube, gussets, sheet and wheels.
- **AndyMark:** full compliant and Stealth tables, tube, elevator kits.
- **Load ratings** for elevator blocks, gussets and tube plugs.
- **Rope:** breaking strength of TTB-0056.
- **Gas springs, surgical tubing and stand-alone cable pulleys** from FRC suppliers.
- **Lead times** for suppliers other than REV Canada.
- **MK4i corner hole layout.** See the swerve research page.

### Sites that refused automated reading

I did not try to get around any block. AndyMark and Studica ask AI crawlers to stay out in `robots.txt`. The WCP, Thrifty Bot and SDS shops asked for human verification after a few requests. VEX returned an error. Chief Delphi also disallows it.

### CAD files downloaded and measured

All are from REV unless noted: REV-21-3555, 3552, 3558 and 2163 (tube), 2296 and 2329 (gussets), 2037 (hub), 2030 and the 3 in and 4 in MAXSpline compliant wheels, 3280 (traction wheel), 2636 and 2618 (bearing blocks), 3613 (tube plug), 6536 (hub adapter), and the WCP 1 x 1 and 2 x 1 drill guides. REV-21-2289 would not open, because the file ended early. No flywheel STEP file could be downloaded.
