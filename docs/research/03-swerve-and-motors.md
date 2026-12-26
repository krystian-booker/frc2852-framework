# 03. MK4i swerve, REV motors and SPARK controllers

Retrieved 2026-12-25. Machine-readable values, with a status and a source for each one, are in [`src/frccad/catalog/data/drive-motors.yaml`](../../src/frccad/catalog/data/drive-motors.yaml).

Words used for confidence: **published** means the manufacturer states it. **Measured** means I measured it in the manufacturer's STEP file. **Calculated** means I derived it, and the formula is given. **Community** means a forum post.

## Summary: what matters for the framework

1. **The MK4i is still sold and has a simple, regular frame interface.** One symmetric part fits all four corners. It bolts to 2 x 1 in tube with six 10-32 x 2.5 in screws at 4.5, 5.5 and 6.5 in from the outer frame corner along each leg, 0.5 in from the outer edge. The steering axis is 2.625 in from both outer edges.
2. **The frame tubes must stop short of the corner.** A 2 x 1 in tube has to start at least 4.20 in from the outer corner (measured by collision test; SDS publishes no number). Starting at 4.25 in gives rail length = outer frame dimension - 8.5 in.
3. **NEO V1.1 and NEO Vortex are both documented in the MK4i, but not with the same parts.** Both use the 8 mm keyed shaft and the same 14-tooth pinion. The Vortex also needs its own 8 mm shaft (REV-21-2807) and a 0.063 in semicircle spacer under each motor.
4. **The Vortex mounting screws are nominally 0.0025 in too long.** The SDS stack-up gives 0.2525 in of engagement (calculated). REV's absolute maximum is 0.25 in, and going deeper permanently damages the controller.
5. **"NEO" is ambiguous.** NEO V1.1 is discontinued. Its replacement, NEO 2.0, has a different shaft (15-tooth spline), body and thread depth. No SDS page I read mentions NEO 2.0. The framework must ask which one the team owns.
6. **Motor constants come in incompatible sets.** The NEO V1.1 page gives a stall torque of 2.6 N m (empirical) and 3.75 N m (theoretical). REV's dynamometer table says 3.0 N m. The NEO 2.0 page gives only the theoretical 3.75 N m. Comparing across sets gives wrong answers.
7. **Some Vortex motors cracked in the MK4i.** A REV representative said publicly that the machined faceplates, date code 2024/12 or later, are the ones to look for in inverted modules such as the MK4i. This is an inspection rule, not a geometry rule. Newer motors carry a 4-digit YYWW mark instead (year, week), so accept about 2449 or later; a mark of 2412 is March 2024 and is too old ([REV staff](https://www.chiefdelphi.com/t/471083/253)).
8. **The CAD needs cleaning before use.** The MK4i STEP has all three gear sets overlapping in the same space and an old NEO body. There is no Vortex version. One SDS "CAD" link is a Parasolid file, which our CAD kernel cannot read.
9. **No CAD redistribution permission was found** at REV or SDS. Download from the vendor and store only the URL, size and SHA-256.

## 1. SDS MK4i module

### 1.1 Status and price

The [MK4i product page](https://www.swervedrivespecialties.com/products/mk4i-swerve-module) listed every NEO and NEO Vortex variant as available on 2026-12-25. Prices are per module, unassembled, without motors, encoder or encoder magnet.

| Motor option | Colson wheel | Billet wheel |
|---|---|---|
| NEO | $365 | $372 |
| NEO Vortex | $370 | $377 |

Kraken X60 and Falcon 500 options also exist, but this team may not use those motors. The page shows no part numbers.

### 1.2 Drive gear ratios

The module has three stages: motor pinion to a 50T gear, a double gear to an offset gear, then a 15T to 45T bevel pair. Only the middle stage changes between L1, L2 and L3. A separate [16T adapter kit](https://web.archive.org/web/20260211235216/https://www.swervedrivespecialties.com/products/kit-adapter-16t-drive-pinion-gear-mk4i) ($30) changes the first stage and gives the "+" ratios.

| Name | Stage 1 | Stage 2 | Stage 3 | Ratio (published) | Exact (calculated) | NEO free speed, ft/s | Vortex free speed, ft/s |
|---|---|---|---|---|---|---|---|
| L1 | 14:50 | 25:19 | 15:45 | 8.14 | 8.1429 | 12.5 | 14.5 |
| L2 | 14:50 | 27:17 | 15:45 | 6.75 | 6.7460 | 15.1 | 17.6 |
| L3 | 14:50 | 28:16 | 15:45 | 6.12 | 6.1224 | 16.6 | 19.3 |
| L1+ | 16:50 | 25:19 | 15:45 | 7.13 | 7.1250 | 14.3 | 16.6 |
| L2+ | 16:50 | 27:17 | 15:45 | 5.9 | 5.9028 | 17.2 | 20.1 |
| L3+ | 16:50 | 28:16 | 15:45 | 5.36 | 5.3571 | 19.0 | 22.1 |

Sources: [14T ratios](https://cdn.shopify.com/s/files/1/0065/4308/1590/files/14T_Gear_Ratios.png), [16T ratios](https://cdn.shopify.com/s/files/1/0065/4308/1590/files/16T_Gear_Ratios.png), [14T free speeds](https://cdn.shopify.com/s/files/1/0065/4308/1590/files/MK4_Free_Speeds.png), [16T free speeds](https://cdn.shopify.com/s/files/1/0065/4308/1590/files/16T_Free_Speeds.png).

SDS computes NEO speed from 5,820 rpm and Vortex speed from 6,784 rpm. REV's own NEO page says [5,676 rpm](https://www.revrobotics.com/rev-21-1650/). With that number the NEO values become 12.2, 14.7 and 16.2 ft/s (calculated with a 4.0 in wheel). These are no-load speeds; a real robot is slower. SDS describes L3 as the aggressive ratio, recommended for light robots.

There is no L4 on the MK4i. L4 belongs to the older MK4.

### 1.3 Steering

The [published ratio](https://www.swervedrivespecialties.com/products/mk4i-swerve-module) is 150/7:1 (21.43). It has two stages: a 14T:50T gear pair, then an HTD 5M belt, 320 mm long (64 teeth) and 15 mm wide, from the [SDS parts list](https://docs.google.com/spreadsheets/d/e/2PACX-1vRaBj1uW-xSqnnxS88V4IZ3n5IXCX9GMpIEEe9FZBd1wKFoiFfEg6jad0Z8pUEr80rSR1mQ-gjS1jYA/pubhtml?gid=0&single=true). The belt stage must be 6:1 (150/7 divided by 50/14, calculated). The pulley tooth counts are not published.

### 1.4 Dimensions

From the [SDS layout drawing](https://drive.google.com/file/d/1fNr419RdcNv3LdQK1J76l6ttHvvl1ztj/view) unless marked. Heights are from the floor with a new wheel and the main plate on top of the frame.

| Dimension | Value | Basis |
|---|---|---|
| Overall plan size | 7.48 x 7.48 in | published (drawn with Falcon motors) |
| Overall plan size, NEO file | 7.65 x 7.65 in | measured, includes wire stubs |
| Plate leg length from the outer corner | 6.69 in | published |
| Steering axis from both outer frame edges | 2.625 in | published, confirmed in CAD |
| Overall height | 6.81 in | published |
| Top of motor plate | 6.063 in | published |
| Top of the 2 in frame tube | 3.75 in | published |
| Bottom of the frame tube | 1.75 in | calculated, 3.75 - 2.00 |
| Underside of bottom plate (ground clearance) | 1.44 in | published |
| Wheel | 4 in diameter x 1.5 in wide | published ([parts page](https://web.archive.org/web/20261010042338/https://www.swervedrivespecialties.com/collections/mk4i-parts)) |
| Wheel swept radius about the steering axis | 2.14 in | calculated, sqrt(2.0^2 + 0.75^2) |
| Mass with two NEOs, encoder and hardware | about 6.0 lb | published ([product page](https://www.swervedrivespecialties.com/products/mk4i-swerve-module)) |
| Mass with two Vortex and two SPARK Flex | about 6.9 lb | calculated, not published; formula in the YAML |

The product page also describes mounting the frame above the main plate for more ground clearance. A [chassis lowering kit](https://web.archive.org/web/20261013024833/https://www.swervedrivespecialties.com/products/kit-chassis-lowering-mk4c-4i-4n) ($30) goes the other way: it drops the frame 7/8 in and leaves about 1/2 in under the bottom plate.

### 1.5 Mounting to the frame

Put the origin at the outer frame corner, with one axis along each rail. Then (measured in the [NEO STEP file](https://drive.google.com/uc?export=download&id=1iK0Yr3t_oIU8X3nC4Ix4_volSijCPy2n)):

- **Frame holes:** (4.5, 0.5), (5.5, 0.5), (6.5, 0.5) and the mirror set (0.5, 4.5), (0.5, 5.5), (0.5, 6.5), in inches.
- **Screws:** six 10-32 x 2.5 in socket head cap screws ([parts list](https://docs.google.com/spreadsheets/d/e/2PACX-1vRaBj1uW-xSqnnxS88V4IZ3n5IXCX9GMpIEEe9FZBd1wKFoiFfEg6jad0Z8pUEr80rSR1mQ-gjS1jYA/pubhtml?gid=0&single=true)). They go up through the bottom plate, through the full 2 in height of the tube, and thread into the main plate. The tube needs 10-32 **clearance** holes through both walls.
- **Corner:** a 1.875 in spacer with a 10-32 x 2.25 in screw at (0.5, 0.5). There is no tube in the corner.
- **Tube:** 2 x 1 in standing on edge. SDS names [pre-drilled tube](https://www.andymark.com/products/pre-drilled-box-tube-extrusion) with 10-32 clearance holes as an example.
- **Subsystem holes:** sixteen 10-32 threaded holes in the top of the main plate, 0.5 in spacing ([layout drawing](https://drive.google.com/file/d/1fNr419RdcNv3LdQK1J76l6ttHvvl1ztj/view)). These are useful for bumpers, brackets and belly-pan tabs.

**Where the tube can start.** I placed a solid 2 x 1 in bar in the STEP model and tested for overlap with the plates. At 4.20 in from the corner there is none. At 4.15 in there is. With the tube end at 4.25 in, the first hole centre is 0.25 in from the cut end.

> Rail cut length = outer frame dimension - 2 x 4.25 in = outer frame dimension - 8.5 in
>
> Wheelbase or track = outer frame dimension - 2 x 2.625 in = outer frame dimension - 5.25 in

Example: a 28 in frame has 19.5 in rails and a 22.75 in wheelbase.

**Left and right.** One part fits all four corners by turning it 90 degrees. The [MK4n](https://web.archive.org/web/20261009031638/https://www.swervedrivespecialties.com/products/mk4n-swerve-module), in contrast, comes in mirrored A and B versions. Because the MK4i is turned and not mirrored, the drive motor sits next to a front or rear rail on two corners and next to a side rail on the other two.

**Bevel gear side.** The bevel gear is on one side of the wheel only. I found no SDS instruction on which way it should face when zeroing. The team must choose a convention (for example, all bevels facing the robot's left) and record it.

### 1.6 How the motors mount

Both motors hang down from the motor plate, shaft up. Each NEO or Vortex uses **three** 10-32 x 1.5 in screws and three 1.125 in spacers ([assembly guide, step 9](https://drive.google.com/file/d/1FBRBFIMH0lY_B9EJXfujerzmCWr5-Bwu/view)). Motor axes, measured from the outer corner: drive (6.25, 2.225) in, steering (2.225, 6.25) in.

**NEO V1.1.** Use the [NEO pinion kit](https://web.archive.org/web/20261010022348/https://www.swervedrivespecialties.com/products/kit-pinion-gear-mk4i) ($24): two 14T gears with an 8 mm keyed bore, two 2 x 2 x 12 mm keys, two push-on retaining rings, one 0.438 in spacer (drive) and one 1 mm shim (steering).

**NEO Vortex.** Use the NEO Vortex pinion kit ($28, also sold as [AndyMark am-5266](https://web.archive.org/web/20250709223856/https://andymark.com/products/sds-mk4i-neo-vortex-pinion-gear-kit)). It is the NEO kit plus two [semicircle spacers](https://web.archive.org/web/20260316094639/https://www.swervedrivespecialties.com/products/spacer-semicircle-0-196-id-x-2-000-bc-x-0-063-th-2-pack). In addition you need, from REV:

- the motor, [REV-21-1652](https://www.revrobotics.com/rev-21-1652/), $90, which ships without a shaft;
- the 8 mm keyed shaft, [REV-21-2807](https://www.revrobotics.com/rev-21-2807/), $11;
- a [SPARK Flex](https://www.revrobotics.com/rev-11-2159/) ($110), or a [Solo Adapter](https://www.revrobotics.com/rev-11-2828/) ($21.75) with a SPARK MAX. The robot bolts to the controller or adapter, not to the motor.

**Screw depth in the Vortex stack (calculated):**

> 1.500 in screw - 0.060 in plate under the head - 1.125 in spacer - 0.0625 in semicircle spacer = 0.2525 in

REV calls [0.25 in the absolute maximum](https://docs.revrobotics.com/brushless/spark-flex/spark-flex-feature-description/mounting-holes) and warns that longer engagement permanently damages the controller. Without the semicircle spacer the depth would be 0.315 in, which is far too deep. Rule for students: never leave the spacer out, and check each screw against the depth gauge etched on the side of the SPARK Flex.

**Low motors.** The bottom of a docked Vortex and Flex ends 1.49 in above the floor (calculated: 4.625 in - 79.7 mm). That is 0.26 in *below* the bottom of the frame tube, and the lowest part is the spinning rotor. A NEO V1.1 ends at 2.39 in. A flat belly pan under the frame needs cut-outs with a guard at each drive and steering motor.

**Tight sideways.** Between the SPARK Flex and the inner face of the 1 in wide frame tube there is 0.044 to 0.097 in, depending on how the motor is turned (calculated from CAD positions). Do not add rivet heads, bolts or brackets there.

### 1.7 Which combinations are supported

| Combination in the MK4i | Status | Evidence |
|---|---|---|
| NEO V1.0/V1.1, drive and steering | Documented | [SDS page](https://www.swervedrivespecialties.com/products/mk4i-swerve-module), [guide](https://drive.google.com/file/d/1FBRBFIMH0lY_B9EJXfujerzmCWr5-Bwu/view) |
| Vortex with 8 mm keyed shaft REV-21-2807 | Documented | SDS page: "works for the NEO Vortex motors with the 8mm keyed shaft" |
| Vortex with Falcon-spline shaft [REV-21-2827](https://www.revrobotics.com/rev-21-2827/) and the Falcon pinion kit | Documented, not advised | SDS says it "can also work", but the shaft spacers are not included and the semicircle spacer is needed. REV has discontinued the shaft |
| Vortex drive with NEO V1.1 steering | Inferred | Same pinion and shaft size for both. The semicircle spacer goes only under the Vortex |
| NEO 2.0 | **Not documented by SDS** | See below |
| Vortex with 15T-spline shaft REV-21-2849 | Not documented by SDS | The spline should match the Kraken pinion; spacing untested |
| NEO 550 | Not supported | Not listed; its 25 mm mounting circle and 1/8 in shaft do not match |

**NEO 2.0 in detail.** The parts suggest it can work. It has the same 2.000 in bolt circle and the same 35 mm shaft length as the V1.1 ([drawing](https://www.revrobotics.com/content/docs/REV-21-1653-DR.PDF)), and its 0.375 in thread depth accepts the 0.315 in engagement without a semicircle spacer. REV gives its shaft the same 15-tooth spline as the [REV-21-2849 shaft](https://www.revrobotics.com/rev-21-2849/), which it calls "Compatible with SplineXS shaft components", and SDS's Kraken kit contains 14T SplineXS pinions. The spacers in that kit are for a different motor. I found no SDS statement and no team report of it working. Treat it as a test-fit project, and ask SDS first.

### 1.8 Vortex faceplate cracks (community and REV forum statement)

In March 2024, teams reported [cracked Vortex faceplates in MK4i modules](https://www.chiefdelphi.com/t/456992). REV staff replied in that thread that the only reports they had seen were of the Vortex on the MK4i, and that in their own testing only a very large direct impact on the motor can had cracked one. Another poster warned that a robot can end up resting on the ends of these motors when it sits on a cart.

In January 2025 a REV representative wrote that the faceplate had changed from die-cast to fully machined aluminum, and that [all motors with date code 2024/12 or later](https://www.chiefdelphi.com/t/471083/250) have the new part. The representative also said that die-cast motors are good motors in general, and that [inverted swerve modules such as the MK4i](https://www.chiefdelphi.com/t/471083/253) are the only case where they would seek out the new faceplate. At that time the motors offered through FIRST Choice were the die-cast ones, so check the date code on donated or voucher motors.

These are forum statements. I found no REV service bulletin about it.

### 1.9 Encoder

SDS lists the CTRE CANcoder, Thrifty Absolute Magnetic Encoder, Redux Canandcoder "or equivalent", with a 0.250 x 0.500 in magnet that comes with the encoder ([SDS page](https://www.swervedrivespecialties.com/products/mk4i-swerve-module)). The team's REV Through Bore Encoder is **not** a listed MK4i option. AndyMark sold a printed adapter, am-5128, but it is [discontinued](https://web.archive.org/web/20260331054035/https://andymark.com/products/rev-through-bore-encoder-to-sds-mk4i-adapter). A [CANcoder](https://web.archive.org/web/20261116215556/https://store.ctr-electronics.com/products/cancoder) costs $73.49 without wires (19-676768) or $94.49 with wires (22-676768).

### 1.10 Wheels and maintenance

To change a wheel, remove the 3/8 x 2-1/2 in shoulder bolt and one wheel mount held by two 1/4-20 x 1 in screws ([guide, step 10](https://drive.google.com/file/d/1FBRBFIMH0lY_B9EJXfujerzmCWr5-Bwu/view)). The billet wheel takes a replaceable neoprene tread ($12) held by eight 10-32 x 1/2 in button screws. Wheels start at $18 (Colson) and $42 (billet) ([parts page](https://web.archive.org/web/20261010042338/https://www.swervedrivespecialties.com/collections/mk4i-parts)). Leave room to do this from below with the bumpers on.

### 1.11 Newer SDS modules, for comparison

- [MK4n](https://web.archive.org/web/20261009031638/https://www.swervedrivespecialties.com/products/mk4n-swerve-module): narrower, 18.75:1 steering, L1+/L2+/L3+ ratios, mirrored A and B parts, accepts a 1/2 in hex encoder.
- [MK4c](https://web.archive.org/web/20261210020552/https://www.swervedrivespecialties.com/products/mk4c-swerve-module): motors on top, 12.8:1 steering, 5.4 lb with NEOs.
- [MK5i](https://web.archive.org/web/20261210211532/https://www.swervedrivespecialties.com/products/mk5i-swerve-module): $395 and up, 26:1 steering, drive ratio changed by swapping only the pinion. SDS names NEO V1.1 and the Vortex with 8 mm shaft as supported.
- [MK5n](https://web.archive.org/web/20261204024920/https://www.swervedrivespecialties.com/products/mk5n-swerve-module): the only listed steering motor is the Kraken X44, so it does not fit this team's motor rule.

## 2. REV motors

### 2.1 Electrical values

All at 12 V.

| Motor | Data set | Free speed, rpm | Free current, A | Stall torque, N m | Stall current, A | Peak power, W |
|---|---|---|---|---|---|---|
| [NEO V1.1](https://www.revrobotics.com/rev-21-1650/) | empirical | 5,676 | 1.8 | 2.6 | 105 | 406 |
| NEO V1.1 | theoretical | - | - | 3.75 | 150 | 540 |
| NEO V1.1 | [REV dynamometer](https://docs.revrobotics.com/brushless/neo/compare), +/-10 % | 5,820 | 2.065 | 3.00 | 160 | 456 |
| [NEO 2.0](https://www.revrobotics.com/rev-21-1653/) | theoretical (only set given) | 5,676 | 1.8 | 3.75 | 150 | 540 |
| [NEO Vortex](https://www.revrobotics.com/rev-21-1652/) | product page | 6,784 | 3.6 | 3.6 | 211 | 640 |
| [NEO 550](https://www.revrobotics.com/rev-21-1651/) | product page | 11,000 | 1.4 | 0.97 | 100 | 279 |

[WPILib 2026](https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java) uses the first, fifth and sixth rows. Using the same values keeps our calculations in agreement with robot simulation code.

At a 40 A limit, REV lists 380 W for the NEO V1.1 and 375 W for the Vortex on the product pages. The Vortex advantage appears only with higher current limits.

### 2.2 Current limits and heat

| Motor | REV suggested limit | Stalled at 12 V, time to failure |
|---|---|---|
| NEO | 40 to 60 A ([source](https://docs.revrobotics.com/brushless/spark-max/gs/make-it-spin)) | about 105 s at 60 A ([FAQ](https://docs.revrobotics.com/brushless/home/faq)) |
| NEO Vortex | 80 A ([source](https://docs.revrobotics.com/brushless/spark-flex/gs/make-it-spin)) | no data found |
| NEO 550 | 20 to 40 A ([source](https://docs.revrobotics.com/brushless/spark-max/gs/make-it-spin)) | 27 s at 40 A, 5.5 s at 60 A, 2.0 s at 80 A; survived 220 s at 20 A ([test](https://docs.revrobotics.com/brushless/neo/locked-rotor-testing)) |

**The SPARK default limit is 80 A.** At that setting a stalled NEO 550 fails in about two seconds. Every design that uses a NEO 550 needs a lower limit written into its documentation.

In REV's [raw NEO data](https://www.revrobotics.com/content/docs/NEOLocked-rotorTestingRawData.zip), the 40 A and 50 A runs lasted the full 180 s, ending at 62 C and 141 C. At 80 A the output began to drop after about 40 s (my reading of the file).

### 2.3 Mechanical interfaces

| | NEO V1.1 | NEO 2.0 | Vortex + Flex | NEO 550 |
|---|---|---|---|---|
| Part number | REV-21-1650 | REV-21-1653 | REV-21-1652 + REV-11-2159 | REV-21-1651 |
| Price | $42.50 clearance, out of stock | $55 | $90 + $110 | $30 |
| Mounting holes | 7 x 10-32 on 2.000 in | 6 x 10-32 on 2.000 in | 6 x 10-32 on 2.000 in | 4 x M3 on 25.0 mm |
| Depth limit | 0.22 in of thread; page says 0.5 in maximum | 0.375 in | **0.25 in** | 4.75 mm of thread, 5 mm maximum |
| Body length | 58.25 mm | 48.0 mm | 79.7 mm docked | 44.5 mm |
| Body size | 60 mm round | 60 mm x 50.8 mm across flats | 60 mm x 2.0 in across flats | 35 mm round |
| Output | 8 mm keyed, 35 mm long | 15T spline, 35 mm long | 1/2 in hex bore, shaft sold separately | 3.175 mm round, 7 mm above the pilot |
| Pilot | 19.05 mm | 19.0 mm | 16.5 mm through bore | 13 mm |
| Mass | 0.938 lb | 0.80 lb | 0.98 lb + 0.31 lb | 0.313 lb |

Sources: product pages above, plus drawings for [NEO V1.1](https://www.revrobotics.com/content/docs/REV-21-1650-V1.1-DR.pdf), [NEO 2.0](https://www.revrobotics.com/content/docs/REV-21-1653-DR.PDF), [Vortex and Flex](https://www.revrobotics.com/content/docs/REV-21-1652-REV-11-2159-DR.pdf) and [NEO 550](https://www.revrobotics.com/content/docs/REV-21-1651-DR.pdf). My STEP measurements agree with these on bolt circle, shaft size and body length.

- **Hole angles are not evenly spaced.** The NEO V1.1 has seven of eight positions at 45 degrees. NEO 2.0 and the Flex have holes at 0, 45, 135, 180, 225 and 315 degrees from the long axis (measured). A bracket drawn with six holes at 60 degrees fits none of them.
- **Exposed rotors.** The Vortex and NEO 2.0 are outrunners: the outer can spins. The NEO 550 also has a [threaded face on its spinning can](https://www.revrobotics.com/content/docs/REV-21-1651-DR.pdf). Keep wires, zip ties and brackets clear.
- **NEO 550 pinions** are pressed on. The [product page](https://www.revrobotics.com/rev-21-1651/) says motors with date code 202109 can have an undersized shaft and need retaining compound.

### 2.4 Vortex shafts

| Shaft | Part number | Price | Length beyond the mounting face |
|---|---|---|---|
| [8 mm keyed](https://www.revrobotics.com/rev-21-2807/) (use this one for the MK4i) | REV-21-2807 | $11.00 | 35.4 mm |
| [15T spline](https://www.revrobotics.com/rev-21-2849/) | REV-21-2849 | $13.00 | 35.2 mm |
| [MAXSwerve key](https://www.revrobotics.com/rev-21-2848/) | REV-21-2848 | $11.00 | not found |
| [7T 20DP gear](https://www.revrobotics.com/rev-21-6800/) | REV-21-6800 | $15.25 | 38.1 mm |
| [MAXPlanetary input kit](https://www.revrobotics.com/rev-21-2130/) | REV-21-2130 | $17.50 | does not apply |
| [Falcon spline](https://www.revrobotics.com/rev-21-2827/) | REV-21-2827 | $10.20, discontinued | 35.2 mm |

REV's [shaft page](https://docs.revrobotics.com/brushless/neo/vortex/vortex-shafts) also allows plain 1/2 in hex shaft of any length through the motor. This suits the team well: a roller or arm shaft can pass directly through a Vortex, and cutting hex shaft is a saw and lathe job. The end screw is 10-32 at [25 +/- 5 in-lb](https://docs.revrobotics.com/brushless/neo/vortex/shaft-installation). REV gave [0.010 in as acceptable runout](https://www.revrobotics.com/blog/neo-vortex-shaft-runout-issue/) and measured about 0.008 in with plain hex shaft, which matters for flywheels.

## 3. Motor controllers

| | [SPARK Flex](https://www.revrobotics.com/rev-11-2159/) | [SPARK MAX](https://www.revrobotics.com/rev-11-2158/) |
|---|---|---|
| Part number | REV-11-2159 | REV-11-2158 |
| Price and stock on 2026-12-25 | $110, out of stock, [expected early January](https://www.revrobotics.com/stock/) | $100, in stock |
| Size | 60 mm x 2.0 in x 28.2 mm | 70 x 35 x 25.5 mm |
| Mass with wires | 142 g | 113.3 g |
| Current | 60 A for 3 minutes, 100 A for 2 s ([specs](https://docs.revrobotics.com/brushless/spark-flex/specs)) | same ([specs](https://docs.revrobotics.com/brushless/spark-max/specs)) |
| Mounting | Six 10-32 holes, 0.25 in maximum | **No screw holes**; notches for zip ties ([drawing](https://www.revrobotics.com/content/docs/REV-11-2158-DR.pdf)) |
| Wires | 12 AWG power and 26 AWG control, 450 mm, captive | 12 AWG, 150 mm at each end; CAN on a 4-pin JST-PH |
| Motors, direct | NEO Vortex | NEO V1.1, NEO 2.0, NEO 550, brushed |
| Motors, with an adapter | NEO, NEO 550, brushed: [Flex Dock REV-11-2858](https://www.revrobotics.com/rev-11-2858/), $32.50 | Vortex: [Solo Adapter REV-11-2828](https://www.revrobotics.com/rev-11-2828/), $21.75 |
| Absolute encoder | [Data port](https://docs.revrobotics.com/brushless/spark-flex/spark-flex-feature-description/data-port), built in | [Data port](https://docs.revrobotics.com/brushless/spark-max/specs/data-port) with adapter REV-11-3326 |

- A Vortex with a Solo Adapter has the same length and mounting pattern as with a SPARK Flex ([docs](https://docs.revrobotics.com/brushless/neo/vortex/solo-adapter)). The mechanical design does not depend on which one is used.
- REV recalled SPARK Flex units [shipped on or before 2024-01-24](https://www.revrobotics.com/blog/spark-flex-recall-replacement/). Checked units have a white dot above the logo.

## 4. CAD files

Every STEP file below opened in build123d 0.15.0. Sizes and hashes were taken on 2026-12-25; more are in the YAML.

| File | Bytes | SHA-256 (start) | Notes |
|---|---|---|---|
| [MK4i, NEO](https://drive.google.com/uc?export=download&id=1iK0Yr3t_oIU8X3nC4Ix4_volSijCPy2n) | 40,653,805 | ee5e74af | 125 solids, loads in 7.5 s, overlapping gears |
| [NEO V1.1](https://www.revrobotics.com/content/cad/REV-21-1650-V1.1.STEP) | 6,496,157 | 50fb9445 | face at Z = 0 |
| [NEO 2.0](https://www.revrobotics.com/content/cad/REV-21-1653.STEP) | 3,353,963 | 4a2906fc | includes 180 mm of straight wire |
| [Vortex + Flex + 8 mm shaft](https://revrobotics.com/content/cad/NEO-Vortex-Moter-and-SPARK-Flex-Motor-Controller-with-8mm-Shaft.STEP) | 22,527,114 | f8a9c317 | "Moter" really is in the URL |
| [NEO 550](https://www.revrobotics.com/content/cad/REV-21-1651.STEP) | 4,708,044 | 4fdcdd97 | |
| [SPARK MAX](https://www.revrobotics.com/content/cad/REV-11-2158.STEP) | 3,047,359 | b8b374fc | not linked from the product page |
| [15T Vortex shaft](https://www.revrobotics.com/content/cad/REV-21-2849.STEP) | 963,058 | 3999185c | |

- The [chassis lowering kit link](https://drive.google.com/uc?export=download&id=19NmMHTbYX0HNe9T8jvx836owgDzhUS9A) delivers a Parasolid `.x_t` file, and the import failed.
- The Flex Dock and Solo Adapter CAD is only on Onshape. The guessed REV address for the Flex Dock returned 404.
- **Permission.** REV's [IP policy](https://www.revrobotics.com/ip-policy/) covers its code, manuals, websites and images and does not mention CAD. The [SDS terms](https://web.archive.org/web/20261009041650/https://www.swervedrivespecialties.com/pages/terms-conditions) (archived copy) say nothing about CAD either. No statement is not permission.
- **Access.** The SDS and AndyMark shops began refusing automated requests during this research. Most SDS and AndyMark facts here come from Internet Archive copies dated in their links; the MK4i product page itself was read live.

## Implications for the framework

1. **MK4i generator.** Provide a `mk4i_corner` interface with the six hole positions, the 2.625 in axis offset, a 4.25 in tube start and a 2.14 in swept-wheel keep-out. Derive rail lengths as L - 8.5 in. Mark the 4.25 in value as our measurement, and confirm it against one real module before cutting tube.
2. **Drill guides.** The six frame holes go through a 2 in tall tube, and drill wander matters. Generate a printed drill guide that registers on the tube end and one face, or use tube pre-drilled at 0.5 in pitch.
3. **Screw-depth check.** Give every tapped hole a `max_screw_depth`. Compute engagement from screw length minus the clamped stack, and fail when it exceeds the limit. Flag anything within 0.02 in. The MK4i Vortex stack should appear as a known warning, with its inspection step.
4. **Motor model as an assembly.** Model motor + controller or adapter + shaft as one unit with its own mount face and length. A bare Vortex must not be placeable.
5. **Motor constants with provenance.** Store named sets (`empirical`, `theoretical`, `dyno`). Default to the WPILib-matching set. Refuse to compare motors across different sets. Mark NEO 2.0 stall values as estimated until REV publishes empirical data.
6. **Ask which NEO.** Make `neo-v1-1` and `neo-2-0` separate catalog items with no plain `neo` alias. Warn when a design buys new V1.1 motors, and when it puts a NEO 2.0 in an MK4i.
7. **Current-limit rule.** Every motor in a design needs an explicit limit. Error if a NEO 550 is above 40 A or left at the controller default.
8. **Keep-outs.** Add rotating keep-out volumes to the Vortex, NEO 2.0 and NEO 550 cans, wire-exit volumes at the controller, and motor cut-outs in any belly-pan generator. Reserve the 0.044 in gap beside the module motors.
9. **STEP filter for the MK4i.** After import, keep one double gear and one offset gear for the chosen ratio, drop the rest and swap in the correct motor model. Without this, mass and collision checks on the module are wrong. For most robot designs a simplified envelope is better than 125 solids.
10. **CAD downloader.** Store URL, byte count and SHA-256. Check that the file begins with `ISO-10303-21` and ends with `END-ISO-10303-21` before importing. Do not commit vendor CAD. When a hash changes, warn and re-measure.
11. **Exact ratios.** Store tooth counts and compute ratios as fractions (steering is 150/7). Speed calculations must say which free speed they use.
12. **Build checklist output.** For an MK4i with Vortex motors, print these: semicircle spacer fitted, screw depth gauged, faceplate mark 202412 or later (6 digits, YYYYMM) or about 2449 or later (4 digits, YYWW), SPARK Flex white dot present if old stock, bevel direction set.

## Conflicts between sources

| Topic | Values | Which to use |
|---|---|---|
| NEO V1.1 free speed | 5,676 rpm (product page, WPILib) or 5,820 rpm (REV dynamometer, SDS speed tables) | 5,676. It is the lower value and matches simulation |
| NEO V1.1 stall torque | 2.6, 3.0 or 3.75 N m | 2.6, the empirical value |
| NEO 2.0 stall values | The product page says "theoretical"; the [docs page](https://docs.revrobotics.com/brushless/neo/2.0) omits the word | Treat as theoretical |
| Vortex constants | 6,784 rpm, 3.6 N m, 211 A (product page) or 6,704 rpm, 3.65 N m, 218 A ([comparison PDF](https://www.revrobotics.com/content/docs/FRC-Brushless-Motor-Power-Comparison.pdf)) | Product page |
| MK4i frame screws | 8-32 (layout drawing) or 10-32 (product page, parts list, current STEP) | 10-32, used since 30 June 2023. Check older modules, which may be 8-32 |
| NEO V1.1 screw depth | 0.22 in of thread (drawing) or "0.5in maximum" (product page) | Probably both: threads 0.22 in long with clearance behind. Design for full use of the 0.22 in and never exceed 0.5 in |
| SPARK Flex mass | 142 g (product page) or 130 g (docs) | 142 g, the safer value |
| SPARK MAX size | 70 x 35 x 25.5 mm (docs) or 69.3 x 34.5 x 25.0 mm (drawing) | Docs value, plus clearance; the STEP is 29.65 mm tall with its wire clip |
| 15T pinion fit | REV docs text says they fit "NEO V1.1" | Error in the docs. V1.1 has a keyed shaft |

## Unknown / could not verify

- Whether SDS approves NEO 2.0 in the MK4i. **Ask SDS.**
- The MK4i tube end position recommended by SDS. My 4.20 in limit comes from CAD only.
- Published MK4i mass with Vortex motors, and centre of mass for any module, motor or controller here.
- Empirical torque and current for NEO 2.0, and stall-survival data for NEO 2.0 and the Vortex.
- Tooth counts of the MK4i steering pulleys. 60T and 10T fit the ratio, belt and measured centre distance.
- Rotor inertia of all four motors, needed for accurate flywheel and arm acceleration.
- Part number of the 8T Vortex shaft gear shown in the REV docs.
- CAD redistribution terms for SDS and REV.
- Which motors and controllers the 2027 rules allow. That belongs to the game-rules research. REV states only that NEO 2.0 is legal "as of the 2026 season".
- Which NEO version, which Vortex date codes and which MK4i screw size (8-32 or 10-32) the team actually owns. Someone must look at the parts.
