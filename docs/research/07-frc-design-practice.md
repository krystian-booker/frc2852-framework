# 07. How successful FRC robots are designed, built and maintained

Research track: design-practice. All sources were opened on 2026-12-25. Numbers in this file are inputs for
validation rules and generators; they are not a substitute for the season manual or for testing.

**How to read the status words.** `manufacturer_verified` = stated by the company that makes the part.
`provisional` = stated by a team, a mentor or a training site (a real source, but third-party practice, not a
specification). `calculated` = worked out here, formula given. `estimated` = an engineering guess whose basis is
given. `unknown` = not found. Nothing in this file is `measured_from_cad`: public CAD releases were located but not
measured (see "Unknown / could not verify").

## Summary: what matters most for the framework

1. **The failures seen most often are ordinary: bad connections, loose or missing fasteners, game pieces jammed inside
   the robot, and bent exposed parts.** The best evidence is the "most common issues" lists written by the mentor who
   runs team 254's help-other-teams crew, in [2024][iss24] and [2025][iss25]. A checker
   that finds missing hard stops, unsupported shafts, unprotected wiring and fasteners nobody can reach is worth more
   than one more decimal place of stress analysis.
2. **Saw-cut tube, gussets, bolts and rivets is a proven construction method, not a compromise.** NASA's design guide
   says a frame can be built "using nothing more than a saw and a hand drill" when it uses bought bearing blocks and
   pre-patterned tube
   ([NASA guide, PDF p. 116][nasa]; all NASA page numbers below are PDF pages). One Open Alliance team standardised
   its tube hole patterns and
   [drills all of them with jigs][5119], doing no CNC work on tubes. (A sponsor laser-cuts its gussets, so this team
   must buy gussets or make simple ones.) That is exactly the case for this project's drill-guide generator.
3. **Do not hang an arm on a planetary gearbox output shaft.** This mistake is common enough to be on that list. Use a
   separate supported pivot and connect it with chain or belt ([2025 list][iss25]). REV also warns that cantilevered
   load reduces the torque a MAXPlanetary can take ([REV load ratings][revload]).
4. **The motors can easily destroy the shafts.** A NEO at stall (2.6 N m, [REV][neo]) reaches the yield torque of a
   1/2 in 6061-T6 hex shaft at only about 20:1, and of 7075-T6 at about 37:1 (calculated, section 6). Current limits
   and hard stops are therefore structural requirements, and they must be data in the model.
5. **"Roller speed = 2 x drive speed" is a conditional rule.** It is right for one powered roller on an object that
   rolls on the floor. With two opposed rollers, or an object that does not roll, about 1 x is normal, and team 254
   itself ran below or near drive speed in [2024][254-24-intake] and [2025][b254-25].
6. **Design for repair is a number, not a feeling.** Team 2910 writes targets such as "electronics reachable in
   under 30 seconds" and "anything outside the bumpers replaceable in under 8 minutes" into its
   [requirements][b2910-25]. The framework can check these with fastener counts and access tests.
7. **Elite manufacturing does not transfer.** Billet bearing blocks, bent and laser-cut 7075, pocketed 1/16 in frame
   tubes, welded A-frames and custom sprockets need CNC. The architecture transfers (dead axles, both sides driven,
   low CG, inline tensioners); the part shapes must be redesigned for saw, drill, lathe and printer.

---

## Findings

### 1. Swerve frame construction

**Size.** The most recent manual limits the frame perimeter to 110 in, the robot to 115 lb without bumpers and
battery, and 135 lb with bumpers (2026 rules R104, R103, R408, read in this [searchable copy of the manual][r2026];
`provisional`, the 2027 values must come from the season package). Real frames:

| Robot | Frame | Frame tube | Belly pan | Drive speed |
|---|---|---|---|---|
| [254, 2025][b254-25] | 29.5 x 29.5 in | 3x1x1/8 in | 1/8 in aluminum, 5/8 in above floor | about 13.2 ft/s |
| [254, 2022][b254-22] | not recorded | 2x1x1/16 in | 1/8 in, not pocketed | 18 ft/s |
| [2056, 2025][b2056-25] | 32 x 28 in | not recorded | plate, corners bolted | 15 ft/s (MK4i L2) |
| [2056, 2026][b2056-26] | 25.5 x 29.5 in | 2x1x1/8 in | 1/16 in solid plate as a shear panel, corners bolted | 15 ft/s |
| [2056, 2023][b2056-23] | 27-3/4 x 31-3/4 in | 2x1x1/8 in | 1/8 in solid plate | 15 ft/s (MK4i L2) |
| [1323, 2025][b1323-25] | 28 x 28 in | 2x2x1/16 in, pocketed | 0.09 in | 16.1 ft/s |
| [2910, 2025][b2910-25] | not recorded | 2x1 in | [7075][2910-7075], thickness not recorded | MK4i L2 |
| [4414, 2026][b4414-26] | 25 x 32 in | not recorded | not recorded | geared 7.67:1 for low current |
| [FRCDesign teaching frame][fd-layout] | 26 x 26 in | 2x1x1/8 in outer, 2x2x1/16 in cross tube allowed | 1/8 in | MK4i example |

**Tube wall.** FRCDesign.org says outer frame tubes should be 1/8 in wall, not 1/16 in ([materials][fd-mat]).
Team 254 has shown why. It bent a 1/16 in front rail by hitting a wall in 2023 and replaced it
with [solid aluminum attached with screws][254-23-rail]. The following year it moved to 1x3 tube plus a solid 1x1 in
bar in front of the intake, and its mentor's advice to everybody is to [bring spare frame rails][iss24].
Bent rails can usually be straightened at least once if they can be removed. For this team the rule is simple:
**2x1x1/8 in outside, and every outside rail must be removable with bolts.**

**Joint pattern.** The FRCDesign frame uses three 2-1/2 in long 10-32 through-bolts on each side plus rivets,
1/8 in gussets between the cross tube and the frame, 0.196 in holes, and rivets with a 0.125 to 0.250 in grip range
([part modeling][fd-part], [adding components][fd-add]). The complete example drivebase should weigh about
[37.2 lb][fd-add].

**MK4i layout numbers from the same lesson** ([layout sketch][fd-layout], `provisional`, confirm against the SDS CAD):
bottom of tube 1.75 in above the floor, wheel clearance box 4.625 in, and tube or belly-pan corner offset 4.25 in
from the frame edge.

**Belly pan.** NASA recommends 1/16 to 1/8 in thick, not pocketed, in aluminum, polycarbonate or wood
([p. 123][nasa]). Pocketing saves only 3 to 4 lb and costs a lot of machine time ([FRCDesign][fd-pocket]).
Without CNC, a solid saw-cut pan is right. It acts as a shear panel that keeps the frame square
([2056, 2026][b2056-26]), and it needs bolts at the corners as well as rivets. Team 2056 also riveted an aluminum
angle along the pan next to the battery [to stop it sagging][b2056-25]. Spectrum has used
[birch plywood pans since 2015][sp-dos].

**Ballast.** Teams add weight on purpose, low down: 2910 used [10 lb brass bars][b2910-25], 2056 put a
[2x1 in steel bar at the rear][b2056-23], and 254 added [two 1/8 in steel belly pans, about 30 lb][254-23-ballast]
after the robot proved tippy. Plan mounting holes for ballast from the start.

### 2. Bumpers

- Leave a 1/4 in gap between bumper and frame; the FRCDesign example also uses 3/4 in ground clearance
  ([bumper exercise][fd-bump]).
- **Heads and plates on the outside of the tube need space too.** One team builds its bumpers for a frame
  [0.5 in larger than the real frame][1323-bump] so that 1/4 in plates fit on the outside.
- Bumpers must come off fast. The 2026 manual gives a guideline of two people in under five minutes (R410,
  [manual copy][r2026]). The 254 mentor recommends designing the mounts at the start and advises against
  [reversible bumpers][iss24]. His default mount is a bolt into a rivet nut.
- A widely copied mount uses studs in the bumper that drop into brackets on the frame and are held by wing nuts;
  a team that moved to it in 2026 [documented its parts list][panda]. FRCDesign shows a similar stud mount using
  3/16 in aluminum. Another option is [toggle clamps on aluminum angle][toggle].
- Weak brackets are a real failure: one team's review says its bumper brackets
  ["bent a lot" and the screws kept backing out][2358-rev].

### 3. Intakes

**Width and placement.** Make the intake as wide as the robot allows ([golden rules][golden],
[FRCDesign][fd-robust]). Through-the-bumper designs lose width and storage space
([6328, 2026][6328-otb]) but are better protected.

**Roller surface speed.** This is the most quoted and most misunderstood number:

- The original rule is "at least 2 x robot max speed", and it includes its reason. With a single top roller, the
  object rolls on the carpet, so its centre moves at only half the roller's surface speed
  ([golden rules][golden]).
- With two opposed rollers the object is pulled from both sides. A post in 6328's 2026 thread works it out: one roller
  instead of two opposed ones needs [twice the surface speed for the same throughput, about half the torque, and
  wastes about 30 % of the ball's energy as spin][6328-2x].
- Team 254 later wrote that the 2 x rule [does not hold for objects that do not roll][254-24-intake], and that
  intaking while reversing at full speed is a requirement that overgears most robots. Its 2025 intake ran at about
  15 ft/s against a 13.2 ft/s drivetrain ([binder][b254-25]), which is 1.14 x (calculated).
- Team 971 teaches surface speed ["on the order of your drivetrain speed"][971-gear].

Formula (from the [golden rules post][golden]):
`surface speed = motor free speed x 0.80 x ratio x roller circumference`.

Reduction needed for a given surface speed, `calculated` from REV free speeds
([NEO 5676 rpm][neo], [Vortex 6784 rpm][vortex], [NEO 550 11000 rpm][n550]):

| Roller OD | Target surface speed | NEO | NEO Vortex | NEO 550 |
|---|---|---|---|---|
| 2 in | 15 ft/s (1 x of 15 ft/s drive) | 2.6:1 | 3.2:1 | 5.1:1 |
| 2 in | 30 ft/s (2 x) | 1.3:1 | 1.6:1 | 2.6:1 |
| 3 in | 15 ft/s | 4.0:1 | 4.7:1 | 7.7:1 |
| 3 in | 30 ft/s | 2.0:1 | 2.4:1 | 3.8:1 |

**Compression.** It depends on the game piece, so it must be a tested parameter and never a constant. Published
values: about [0.35 in roller to floor and 5/8 in between rollers][6328-comp] for 6328's 2026 foam ball; about
[0.125 in][b1323-25] to hold a rigid pipe (1323, 2025); 0.5 in between two rollers
([6377, 2025][b6377]); 0.5 in with a 4 in wheel in the [FRCDesign shooter][fd-comp]; and about
[0.9 to 1 in][6328-shoot] in the 6328 2026 shooter, where more compression slowed the wheel more on each shot. Add
grip before adding squeeze: more squeeze also means more drag and current ([golden rules][golden]).
Compliant roller for a rigid object, rigid roller for a soft object.

**Structure.**

- 1/4 in polycarbonate side plates with "plenty of material around holes" and small holes only. That is one reason
  dead-axle rollers are good: each plate needs only a bolt hole ([golden rules][golden]).
- Where a bolt passes through polycarbonate, 254 uses [aluminum spacers and fender washers][b254-25] so the plate is
  not crushed or cracked; 2056 uses [large aluminum clamping plates][b2056-25].
- Polycarbonate is not unbreakable. One engineer reports [many fracture failures starting at holes and rack
  teeth][pc-frac]; team 1678's intake plates [snapped where a tube passed through and left the least
  material][1678-roller]; another team's [climber plates cracked at the screws][2358-rev].
- Exposed rods need to be bigger than they look. 2910 bent a [1/4-20 bolt, then a 3/8 in steel rod, and only a
  1/2 in steel rod survived][2910-rod].
- Let the intake give. 2056 (2026) used a [low stator current limit so the intake retracts like a spring][b2056-26]
  when it hits something. 254 bolted its double polycarbonate plates together [only at the tip and rear][254-23-int]
  so they could flex sideways.

**Deploy pivot.** FRCDesign suggests [30:1 to 42:1][fd-ipiv] for most intakes. Elite robots range wider: 254 about
43:1 (calculated from the gears in its [binder][b254-25]), 2056 [51:1][b2056-25], 1323 [42.67:1 and
64:1][b1323-25], 2910 [79.37:1][b2910-26]. Typical goals are deploy in under 0.5 s ([254][b254-25],
[2910][b2910-26]). **Drive both sides of a wide intake** through a cross shaft: 254, 2056, 1323 and
[FRCDesign][fd-ipiv] all do. A simple design needs no absolute encoder if it zeroes against a hard stop
([FRCDesign][fd-ipiv]).

### 4. Arms and pivots

**Reduction and motor count** (all `provisional`, team practice):

| Source | Mechanism | Motors | Total reduction |
|---|---|---|---|
| [2056, 2023][b2056-23] | shoulder, two 50 lb gas springs | 1 Falcon | 133:1, last stage #35 chain |
| [2056, 2023][b2056-23] | elbow | 1 | 138:1, last stage #25 chain |
| [1323, 2025][b1323-25] | shoulder | 1 Kraken X44 on each of its gearboxes | 182.25:1 |
| [2910, 2025][b2910-25] | telescoping arm pivot | 3 Kraken X60 | 120.83:1, last stage #35 chain |
| [6328, 2023][fd-6328] | arm shoulder | see page | 228:1 including chain |
| [Robust Arms guide][arms] | general advice | 2 CIM-class | 160:1 to 200:1, last stage #35 chain |
| [971 lecture][971-gear] | general advice | - | about 177:1 for a CIM at 180 deg/s |
| [FRCDesign][fd-torque] | general advice | - | 30:1 to 200:1 |

These ratios are for Krakens, Falcons and CIMs. **Copy the output speed and torque, not the ratio.** A NEO or Vortex
needs its own calculation.

**Rules that repeat across sources:**

- **Dead axle.** The tube stays still and stiffens the structure, and the sprocket bolts straight to the arm.
  FRCDesign uses [7/8 in OD tube][fd-strength] because bushings with 7/8 in bore and 1.125 in OD fit the bearing bore
  of ordinary sprockets. 3/4 in works the same way.
- **Do not cantilever the arm on a planetary gearbox** ([2025 list][iss25]).
- **At most three reduction stages, counting the sprocket**, to limit backlash ([FRCDesign][fd-back]).
- **As much reduction as possible at the pivot itself, and the sensor close to the pivot**
  ([NASA pp. 134-135][nasa]).
- **Absolute encoder 1:1 with the pivot.** On a dead axle it needs a small 1:1 belt ([FRCDesign][fd-ctrl],
  [Robust Arms][arms]).
- **Keep the two pivot supports close to the arm.** Too wide a gap bends the axle. The guide suggests about 6 to 7 in
  between support tubes; under 5 in is hard to package and over 8 in is "sketchy" ([Robust Arms][arms]). The author
  calls these numbers judgement, not analysis, so confidence is low.
- **Bolt the big sprocket through both arm plates with 1/4-20 bolts.** 2910 moved from nine 10-32 screws into one
  plate (one sheared) to [four 1/4-20 bolts through both plates][2910-sprk]. Other teams report
  [six 10-32 screws sheared clean][arm1072] and [six 1/4-20 of unknown grade failing by fatigue][arm548].
- **Make the arm removable.** 2910's comes off with [one bolt in the axle][b2910-25].
- **Counterbalance if it is cheap.** Two gas springs made 2056's shoulder close to
  [weight neutral][2056-ctrl]. A 2910 mentor's answer is the opposite: with four motors,
  [not needed][2910-cb]. Both work.

**Stiffness.** Team 971's 2023 controllability lecture targets a first-mode frequency of 4 to 5 Hz for an arm.
An early model of its 2018 robot predicted about 10 Hz while the real robot measured about 4.2 Hz; with
transmission stiffness added the model gave 4.3 Hz
([slides][971-ctrl]). A framework that only models plates and tubes will be too optimistic.

### 5. Elevators

| Topic | Continuous rigging | Cascade rigging |
|---|---|---|
| Moving mass | carriage moves first, least mass ([254][254-23-casc]) | all stages move together, CG is higher at mid travel ([FRCDesign][fd-elev]) |
| Stiffness at mid height | can end up with least overlap ([2358][2358-arm]) | keeps most overlap ([254][254-23-casc]) |
| Parts and repair | long single run; a mistake costs a whole new run ([2358][2358-arm]) | short runs, more bought parts, least manufacturing ([FRCDesign][fd-elev]) |

- **Pick single stage if it reaches.** NASA says a single stage comes close to doubling robot height and is many
  times enough, while multi-stage elevators are much more complex and hard to build without excess slop, and says the
  bottom stage needs more bearing spread than the top ([p. 124][nasa]). For a team with limited machining FRCDesign
  teaches [cascade][fd-elev].
- **A no-CNC belt-in-tube continuous elevator exists.** Its design goal was "no tube CNC and just a band saw and a
  vendor kit". It uses REV clamping bearing blocks, 3/16 in plates, printed crush blocks and MAXPlanetary gearboxes,
  with one 1.25 in hole made with a hole saw ([post with CAD link][nocnc-elev]). This is the closest public match to
  this team's shop. The plates still have to be made.
- **Bearing spread (overlap) at full extension:** team 254 aims for [6 to 12 in][254-span] depending on load, and says
  3 in means "add a stage". Its 2018 lift dropped to about 5 in at the hard stop. Another forum answer would not go
  much below [8 in][elev8]. The physics: bearing
  force = moment / spread, so a 20 lb carriage with its CG 12 in forward loads the bearings with 40 lb at 6 in of
  spread and 80 lb at 3 in (calculated).
- **Thin tube dents under bearings.** A single 3/4 in OD bearing on 1/16 in wall starts to deform the tube, so 254
  [stacks two bearings side by side][254-span].
- **Fit:** bearings should run line-to-line or with [a few thousandths of an inch of preload][1690-elev] (one forum
  answer). Rivet heads and gussets
  inside the stage are a classic interference: one team's stage [bound on the riveted gussets][2358-bind] and its base
  tubes bowed inward after assembly. Check the swept path of the blocks against every fastener head.
- **Stop the uprights spreading.** 254 had sway and a slow robot until it replaced
  [1/4 in plate cross bars with 2x1 tube][254-25-brace]. The same post says an A-frame broke where tube plugs were too
  short. Use knee braces and full-width cross tubes, close to the uprights.
- **PLA bearing blocks fail.** One team broke [every printed PLA block][pla-block] it made and replaced them with
  billet. Printed crush blocks and spacers are fine; printed blocks that carry the bearing load are not proven.
- **Rigging:** Dyneema stretches; 2358 changed to [1/16 in stainless wire rope][2358-arm] and saw much less drift. Put
  rigging on the outside, where it can be replaced. Rope or cable must run on pulleys, never over an edge
  ([2024 list][iss24]).
- **Speed targets:** full travel in under 1 s ([254][b254-25], [971][971-gear]); 2910 aims for
  [0.25 to 0.5 s][b2910-25] for all movements.
- **Constant-force springs:** Spectrum puts them on [all elevators][sp-dos]. They help the motor hold but do not
  reduce moving mass ([971][971-gear]).

### 6. Shafts, bearings and axles

**Live, dead and zombie.** 254's comparison: a dead axle is usually lighter and stronger because it is also a
standoff and the plates need no large bearing holes; a live axle is needed when the shaft must pass through a plate or
when the roller is smaller than about 1 in OD ([roller design post][254-roller]). Spectrum's rule is stricter:
[avoid live shafts][sp-dos] where you can. A "zombie axle" is a live shaft
inside a dead tube ([FRCDesign][fd-zombie]).

**Bearings.** Use [exactly two fixed bearing points per shaft][fd-fric]; a third one binds. Put pulleys and sprockets
close to a bearing. In polycarbonate, use bearing retainers or "hats" rather than a press fit
([motion components][fd-motion]). In thin tube, bolt on a [bearing plate thicker than the tube wall][5119].

**Retention.** Best practice is a bolt and washer in the tapped shaft end ([motion components][fd-motion]).
This suits the team's lathe. For snap-ring grooves Spectrum leaves [0.06 in from groove to shaft end][sp-dos].

**Dead-axle rollers.** Polycarbonate tube, printed end caps holding bearings, a bolt or tube through the middle
([FRCDesign][fd-rollers]). 1678's version is [plate, spacer, two bearings, nut on a bolt][1678-roller]. Tube nuts are
the easy way to bolt into a tube; two per end are stronger ([motion components][fd-motion]). Needle bearings running
directly on an aluminum axle tube [wear it][roller-wear], so list it as an inspection item.

**How strong is a hex shaft?** Hex shafts twist every year, usually when a high-ratio gearbox pushes a mechanism past
its hard stop ([thread][hex19]). Other reports: [100:1 on one NEO][hex43] twisted Churro and rounded an aluminum hex
shaft; [one-side drive][hex7] twisted a long climber shaft; [6061 twisted where 7075 survived][hex16]; and
[175 to 231 ft-lb][hex33] broke steel.

Calculated limit: for a regular hexagon of width `s` across flats, `T_yield = 0.1876 x s^3 x 0.577 x Sy`. The 0.1876
factor comes from a numerical solution of the torsion problem made for this report; no handbook copy was opened to
confirm it. Minimum yield strengths, 240 MPa for [6061-T6][al6061] and 430 MPa for [7075-T6][al7075], are from
Wikipedia, so the results are `calculated` from a `provisional` input.

| Shaft | Yield torque | NEO at stall reaches it at | Vortex at stall | NEO 550 at stall | NEO at 40 A | Vortex at 40 A |
|---|---|---|---|---|---|---|
| 1/2 in hex 6061-T6 | 53 N m (39 ft-lb) | 20:1 | 15:1 | 55:1 | 54:1 | 78:1 |
| 1/2 in hex 7075-T6 | 95 N m (70 ft-lb) | 37:1 | 26:1 | 98:1 | 96:1 | 140:1 |
| 3/8 in hex 7075-T6 | 40 N m (30 ft-lb) | 15:1 | 11:1 | 41:1 | 41:1 | 59:1 |

Assumptions: stall torque and current from REV ([NEO][neo] 2.6 N m, 105 A; [Vortex][vortex] 3.6 N m, 211 A;
[NEO 550][n550] 0.97 N m, 100 A), torque proportional to current, no gear losses, one motor, no shock. Round-edged
hex, drilled ends and grooves are weaker. The table fits the reports above: a NEO at 100:1 is over the
7075 limit even with a 40 A limit.

**MAXPlanetary limits** (`manufacturer_verified`, static, at the stage output, [REV][revload]): 2:1 fails at 185 N m,
3:1 survived 290, 4:1 fails at 270, 5:1 fails at 240, 9:1 fails at 180, and the 1/2 in hex socket output fails at
250 N m. Shock can break it below these values, and the 2:1 stage belongs nearest the motor. In most builds the
aluminum hex shaft is the weaker part.

**NEO Vortex.** The most robust use seen by the 254 crew was a hex shaft
[supported on both sides of the motor][iss24]. Do not take side load on the rotor shell; it is
[carried by two bearings at one end][vortex-shell].

### 7. Chain, belt and gear centre distances

| Item | Value | Source |
|---|---|---|
| Gears | add 0.002 to 0.003 in, always positive | [adders thread][adders] |
| #25 chain | add 0.018 in, for typical runs only | [adders thread][adders], [test-based post][adders-test] |
| #35 chain | add 0.012 in | [adders thread][adders], [NASA p. 87][nasa] |
| Belts, arm or elevator or drive | exact centre distance | [NASA p. 90][nasa] |
| Belts, light and fast rollers | subtract 0.01 to 0.02 in | [FRCDesign][fd-fric] |
| Chain with zero adder | works for runs up to about 4 to 5 in | [adders thread][adders] |
| Chain over about 18 in | needs a tensioner | [adders thread][adders] |
| Chain length | whole links, even number, no half link | [FRCDesign][fd-chain], [NASA p. 85][nasa] |
| Chain clearance diameter | pitch diameter + one pitch | [WCP][wcp-chain] |

- **No CNC changes this section.** These adders assume accurate bearing holes. A hand-drilled plate can miss by much
  more than 0.018 in (`estimated`: the team should measure its own jigs). So for this team **every chain run gets an
  adjuster**, and belt runs need a slot, cam or idler, unless both bearings sit in one printed or purchased part. One
  long-time mentor says his team [puts an adjuster on every chain][chain-adj] for this reason.
- **Tensioner choices that need no CNC:** inline turnbuckle or bought inline tensioner on a run that never reaches a
  sprocket ([FRCDesign][fd-tens]); slotted dead axle with [jack screws on both sides, then clamp][2056-jack]; bought
  cam against the axle ([2910][2910-cam]).
- **#35 for low precision.** NASA calls #35 more forgiving of misalignment and nearly impossible to break, and a good
  choice without precision machining ([p. 86][nasa]). It is heavier. Use #25 where alignment is good.
- **Chain does not stretch much; it wears in** ([post][chain-adj]). So check the tension again after early running
  (our conclusion, not a quoted rule).

### 8. Bolts, rivets, holes and edges

**Standard sizes.** #10 clearance hole 0.196 in; 1/4-20 clearance 0.257 in; tap drills 0.159 and 0.201 in
([FRCDesign][fd-fast]). 3/16 in rivets share the #10 hole, and WCP uses
[#10 holes and 3/16 in rivets][wcp-std] as its system standard. **Printed** #10 holes should be modelled at [0.205 to 0.210 in][sp-print].

**Bolt or rivet?** The sources disagree in tone but not in practice:

- Rivets are quick, light and good for spread-out loads such as gussets. A worked example uses 250 lbf shear per
  3/16 in aluminum rivet: [12 rivets on one swerve module hold a 120 lb robot through a 25 g stop][swag].
- FRCDesign wants [at least one bolt in every riveted structural joint][fd-fast]. Elite robots do the same:
  [bolted baseplate corners][b2056-26].
- Bolt anything that must come off at an event. Use rivets for parts that stay on. Aluminum rivets come off fast with
  [flush cutters][rivet-cut], without chips near electronics.
- Do not over-rivet. The same engineer estimated a photographed 36-rivet gusset needed
  [half or fewer, and gusset plate about as thick as the tube wall][swag2].
- At least [three fasteners, not in one line][three], wherever there is a moment.
- Rivet grip range must contain the measured stack ([FRCDesign][fd-fast]).

**Edge distance.** This research found no FRC source with a number. General engineering: the Aluminum Design Manual
 minimum for screws is
1.5 x diameter from hole centre to edge, and [2 x is the usual target for full strength][edge] (second-hand, the ADM
itself was not opened). For 2 x: #10 bolt 0.38 in, 3/16 in rivet 0.375 in, 1/4 in bolt 0.50 in (calculated).
A hole on the centreline of a 1 in tube face is 0.5 in from each edge, so it passes for all three, with no margin for
1/4 in. For polycarbonate
use more, because cracks start at holes ([post][pc-frac]); 2.5 to 3 x is `estimated`, not sourced.
Near a bend, keep holes at least 2 x material thickness away ([NASA p. 48][nasa]).

**Clamping a tube.** A bolt through a hollow tube needs a crush block or spacer, above all with 1/16 in wall
([FRCDesign][fd-3dp]). Crush blocks [print well][5119] and can hold captive nuts. Spacers with a through-bolt are
better than standoffs because the bolt can be preloaded ([NASA p. 46][nasa]).

**Threadlocker.** Never on polycarbonate or near it ([REV][rev-pc]). Use nylon-insert lock nuts there. Use threadlocker
in swerve modules, where [loose screws make modules fall apart][iss24].

### 9. Wiring

- Electrical faults were 1678's ["major match-losers"][1678-el]. Its standards: battery cable tied down 4 in from the
  main breaker, lugs that cannot rotate, breaker terminals covered, and every power wire pull-tested before each
  practice.
- 2056 plans the whole layout in CAD, including zip-tie holes, and gives every connection strain relief
  ([binder][b2056-25]).
- Hot-glue the friction-fit CAN and encoder plugs on SPARK controllers; protect NEO encoder wires, which are
  ["super fragile"][iss25].
- Moving wire: fill an energy chain to [no more than 60 %][iss25], keep connectors out of the moving section, and give
  it one strain-relieved break point at the end. Leave space from the start: one team's [season review][2358-rev] lists
  too little early wiring planning up the elevator, loose lever connectors, and a wire cut by the wire rope.
- Cover the main breaker and the controllers against loose game pieces ([2024 list][iss24]).
- WAGO lever connectors are rated [30 A][iss24].

### 10. Battery

The battery must stay in place even upside down (2026 R606, [manual copy][r2026]). It weighs about 13 lb, so it goes
on the belly pan with a [1 or 2 in wide buckle strap][fd-batt] around battery and pan, inside a frame that stops it
sliding. FRCDesign's holder has a [6.705 x 7.225 in opening][fd-batth] in 1/8 in aluminum. That plate shape needs a
router; angle stock or a printed TPU corner ([2910 prints TPU mounts][b2910-25]) does the same job. Do not depend on
friction. Check for a clear vertical or side path to pull it out.

### 11. Centre of gravity

- 2910's requirement: CG near the centre and below the top of the bumpers when travelling, with a target
  [below 7 in][b2910-25]. The real robot was about [8.5 in in its scoring-travel pose and "still plenty
  stable"][2910-cg].
- For the extended pose 2910 uses a "30 degree triangle to wheelbase". The binder does not define the construction, so
  the framework should not guess it.
- A rule we can calculate: a robot cannot tip itself by accelerating or braking if `h < (b / 2) / mu`, where `h` is CG
  height, `b` the distance between wheel contact lines and `mu` the peak traction as a fraction of weight. With
  [mu of 1.1 to 1.3][971-gear] and `b` = 21 in this gives 8.1 to 9.5 in, which fits both 2910 numbers. It assumes a
  centred CG and no contact with other robots. If the CG is off centre, use the shorter distance to the wheel line.
- Order the motion: extend only after the arm is [close to its target angle][2910-seq].

### 12. Maintenance, spares and repair time

| Fact | Value | Source |
|---|---|---|
| Electronics reachable | under 30 s | [2910 requirement][b2910-25] |
| Anything outside the bumpers replaced | under 8 min (2025), intake under 7 min (2026) | [2025][b2910-25], [2026][b2910-26] |
| Tested spare subsystem swap | "most swaps" under 5 min | [pit thread][pit] |
| Spare telescoping arm swap | 10 min | [2910 thread][arm-swap] |
| Re-rigging that kind of arm | about 1 h; its wiring and energy chain 2 h or more | [2910 thread][arm-rig] |
| Gearbox buried in the belly pan, stripped holes | almost 1 h | [breakage thread][buried] |
| Swerve tread | replaced 1 to 2 times per competition | [swerve needs thread][tread] |
| Spare swerve module | carry one complete, and practise swapping it "in minutes" | [swerve needs thread][tread] |
| Redoing an assembly | at least 3 x the time of doing it once | [971 slides][971-dfs] |
| Effect of reliability | for even alliances, losing one match to a failure cuts the chance of advancing from 50 % to 25 % | [971 slides][971-dfs] |

971's slides add practical checks: identical left and right parts, nuts where a wrench fits, tensioners that can be
reached, outside mechanisms replaceable as a unit, and a serviceability and wire-routing review before parts are
released for manufacture. 1678 avoided whole-mechanism swaps because they meant
[de-soldering connections][1678-roller], so each swappable unit needs a planned connector at its fixed end.

**Common failure modes, most useful first:** loose or damaged wiring and CAN; missing screws, spacers or grease in
swerve modules; game pieces jammed inside; bumpers that are slow to remove; arms hung on planetary shafts; bent frame
rails and intakes; ropes cut on sharp edges; climbers not above the CG; climbers that fall when power is cut
([2024][iss24], [2025][iss25]).

**Simplicity.** Team 1114's first golden rule is to [build within your team's limits][1114]; its second, that three
functions done at 10/10 beat five at 6/10.

---

## (a) Design heuristics table, for coding as validation rules

Severity: E = error, W = warning, I = information. Confidence: H, M, L. "Range" is the spread seen in the sources.
Status is `provisional` unless stated.

| ID | Rule | Default value | Range seen | Sev | Conf | Source |
|---|---|---|---|---|---|---|
| FRM-01 | Outer frame tube wall | 0.125 in minimum | 0.0625 to 0.125 | W | H | [materials][fd-mat], [bent rail][254-23-rail] |
| FRM-02 | Outer rails removable with bolts, spare cut | required | - | W | H | [2024 list][iss24] |
| FRM-03 | Belly pan thickness, aluminum | 0.125 in | 0.0625 to 0.125 | W | H | [NASA p. 123][nasa] |
| FRM-04 | Riveted structural joint also has a bolt | 1 or more | 1 to 4 | W | M | [fasteners][fd-fast] |
| FRM-05 | Fasteners in a joint carrying moment, not collinear | 3 or more | 3 to 4 | W | M | [post][three] |
| FRM-06 | Through-bolt in hollow tube has crush block or spacer | required for 1/16 in wall, advised for 1/8 in | - | E / W | H | [3D printing][fd-3dp] |
| FAS-01 | #10 clearance hole, drilled | 0.196 in | 0.196 to 0.203 | E | H | [fasteners][fd-fast], [Spectrum][sp-ref] |
| FAS-02 | #10 clearance hole, printed (model size) | 0.2075 in | 0.205 to 0.210 | W | M | [Spectrum][sp-print] |
| FAS-03 | Edge distance in aluminum, hole centre to edge | 2.0 x D | error below 1.5 x D | W / E | M | [article citing ADM][edge] |
| FAS-04 | Edge distance in polycarbonate | 2.5 x D | - | W | L | `estimated` from [PC fracture reports][pc-frac] |
| FAS-05 | Rivet grip range contains stack thickness | required | - | E | H | [fasteners][fd-fast] |
| FAS-06 | Thread engagement in tapped wall | 5 threads | 4 allowed at low load | W | M | [fasteners][fd-fast] |
| FAS-07 | No threadlocker touching polycarbonate | required | - | E | H | [REV][rev-pc], `manufacturer_verified` |
| FAS-08 | Arm sprocket bolts | 1/4-20, through both plates | 10-32 has sheared | W | M | [2910][2910-sprk], [1072][arm1072] |
| SHF-01 | Fixed bearing points per shaft | exactly 2 | - | W | H | [FRCDesign][fd-fric] |
| SHF-02 | Shaft torque at current limit below yield / safety factor | factor 1.5 | 1.5 to 3 quoted | E | M | `calculated`, section 6; factors from [thread][fos] |
| SHF-03 | Torque at each MAXPlanetary stage below REV limit | see section 6 | - | E | H | [REV][revload], `manufacturer_verified` |
| SHF-04 | Arm mass carried by planetary output shaft | not allowed | - | E | H | [2025 list][iss25] |
| SHF-05 | Every shaft, bearing and axle retained both ways | required | - | E | H | [motion components][fd-motion] |
| SHF-06 | Vortex output shaft supported on both sides | required for side load | - | W | M | [2024 list][iss24] |
| SHF-07 | Mechanism wider than 12 in driven on both sides | required | 12 in is `estimated` | W | L | [FRCDesign][fd-ipiv], [failure][hex7] |
| PIV-01 | Hard stop at both ends of travel | required | - | E | H | [FRCDesign][fd-ctrl] |
| PIV-02 | Reduction stages, sprocket included | 3 maximum | 3 to 4 | I | M | [FRCDesign][fd-back] |
| PIV-03 | Gap between pivot support tubes (wider bends the axle) | 7 in, warn above 8 in | 5 to 8 in | W | L | [Robust Arms][arms] |
| PIV-04 | Absolute encoder ratio to pivot | 1:1 | - | W | H | [FRCDesign][fd-ctrl] |
| PIV-05 | Dead axle OD for arms | 0.875 in | 0.75 to 2.5 in | I | M | [FRCDesign][fd-strength] |
| PIV-06 | Arm first natural frequency | 4 Hz minimum | 4 to 5 Hz | I | M | [971 slides][971-ctrl] |
| INT-01 | Roller surface speed, one roller, rolling object | 2.0 x drive speed | 1 to 2 or more | W | M | [golden rules][golden] |
| INT-02 | Roller surface speed, opposed rollers or non-rolling object | 1.0 x drive speed | about 0.9 to 2 | W | M | [6328][6328-2x], [254][254-24-intake] |
| INT-03 | Roller power margin: free speed used in calculation | 80 % | - | I | M | [golden rules][golden] |
| INT-04 | Intake deploy time | 0.5 s maximum | 0.15 to 0.5 s | W | M | [254][b254-25], [2910][b2910-26] |
| INT-05 | Intake side plates | 0.25 in polycarbonate | 0.236 to 0.25 in | I | H | [golden rules][golden] |
| INT-06 | Compression recorded as a tested value per game piece | required | 0.125 to 1.0 in | W | H | section 3 |
| ELV-01 | Bearing spread at full extension | 8 in; error below 5 in | 6 to 12 in | W / E | M | [254][254-span], [post][elev8] |
| ELV-02 | Full travel time | 1.0 s maximum | 0.3 to 1.0 s | I | M | [971][971-gear], [254][b254-25] |
| ELV-03 | Bearing on 1/16 in wall: doubled bearing or thicker wall | required under lifting moment | - | W | M | [254][254-span] |
| ELV-04 | No fastener head in the swept path of a bearing block | required | - | E | H | [2358][2358-bind] |
| PWR-01 | #25 chain centre-distance adder | +0.018 in | 0.012 to 0.018 | I | M | [thread][adders] |
| PWR-02 | #35 chain centre-distance adder | +0.012 in | 0.012 to 0.018 | I | M | [thread][adders] |
| PWR-03 | Gear centre-distance adder | +0.003 in | 0.002 to 0.003 | W | H | [thread][adders] |
| PWR-04 | Belt adder, positioning mechanism / fast roller | 0 / -0.015 in | 0 to -0.060 | I | M | [NASA p. 90][nasa], [FRCDesign][fd-fric] |
| PWR-05 | Chain run has a tensioner | required when hand drilled, or run over 18 in | - | W | M | [thread][adders], [post][chain-adj] |
| PWR-06 | Even number of links, no half link | required | - | W | H | [FRCDesign][fd-chain] |
| PWR-07 | Swept chain envelope uses pitch diameter + pitch | required | - | E | H | [WCP][wcp-chain] |
| WIR-01 | Energy chain fill | 60 % maximum | - | W | M | [2025 list][iss25] |
| WIR-02 | No connector inside a moving wire section | required | - | W | H | [2025 list][iss25] |
| WIR-03 | Battery cable tied near main breaker | within 4 in | - | W | M | [1678][1678-el] |
| CG-01 | CG height, travel pose | below (b/2)/1.3, and 7 in as goal | 7 to 8.5 in | W | M | [2910][b2910-25], `calculated` |
| CG-02 | Climber lift point above CG in plan view | required unless there is a reaction point | - | W | H | [2024 list][iss24] |
| BMP-01 | Bumper to frame gap | 0.25 in, plus outside plates and heads | 0.25 to 0.5 in | W | M | [FRCDesign][fd-bump], [post][1323-bump] |
| BMP-02 | Bumper removal, two people | under 5 min | - | W | H | R410 in [manual copy][r2026]; confirm for 2027 |
| SRV-01 | Outside-frame module swap | under 8 min | 5 to 10 min | W | M | [2910][b2910-25] |
| SRV-02 | Reach any electronic device | under 30 s | - | W | M | [2910][b2910-25] |
| SRV-03 | Fasteners to remove a swappable module | 8 maximum | 1 to 8 | W | L | `estimated`: 8 min target, about 30 s per bolt plus handling |
| BAT-01 | Battery held in all directions, plus strap 1 in or wider | required | 1 to 2 in | E | H | [FRCDesign][fd-batt], R606 in [manual copy][r2026] |

## (b) Construction patterns that should become generators

Listed in build order. "Shop" says how this team makes it.

| # | Generator | What it should produce | Shop |
|---|---|---|---|
| 1 | Swerve frame, tube and gusset | four 2x1x1/8 in rails, cross tubes, module hole patterns, cut list, bolt and rivet list | saw, drill jigs |
| 2 | Tube drill guide and saw stop | printed jig that indexes on a tube end and a drilled hole, matching the 0.5 in pattern; Spectrum's [box-tube cutting jig][sp-tips] is a model | printer |
| 3 | Belly pan | solid plate, hole pattern matching the frame, corner bolts, zip-tie holes, stiffener angle at the battery, print-out drill template | saw, hand drill |
| 4 | Gusset and tube-plug joints | L, T and corner gussets with edge-distance checks; option to use bought gussets or plugs | bought, or saw and drill |
| 5 | Crush block | printed insert for any tube size and wall, with bolt holes and captive nuts | printer |
| 6 | Bumper set with stud mounts | plywood sizes, foam, stud positions, frame brackets, clearance to outside plates | saw, drill |
| 7 | Battery holder | stops on all sides, strap slots, removal path volume | angle stock, printer |
| 8 | Electronics layout | keep-outs, wrench and cable space, hole pattern, breaker cover | printer, drill |
| 9 | Dead-axle roller | polycarbonate tube, printed end caps with bearing pockets, axle tube or bolt, spacers, grip layer, end pulley | saw, lathe, printer |
| 10 | Slapdown intake | two polycarbonate arms made of straight cuts, 2 to 3 rollers, cross shaft driving both sides, hard stops, bumper clearance | saw, drill, printer |
| 11 | Dead-axle pivot tower | 2x1 in uprights, 3/4 or 7/8 in dead axle, bushings, bolted plate sprocket, 1:1 encoder drive, hard stops | saw, drill, lathe |
| 12 | MAXPlanetary drive module | gearbox mount, output shaft with a second bearing, small sprocket, torque check of every stage | bought parts, drill |
| 13 | Chain or belt run with adjuster | tooth counts, whole links, adder, tensioner type and travel, swept envelope | bought parts, printer |
| 14 | Cascade elevator, 1 or 2 stage | tubes, bought bearing blocks, cross tubes, knee braces, rigging paths, overlap check, spring mount | saw, drill, printer |
| 15 | Printed pulley or hub | HTD profile, bolted plate or metal hex insert, never hex in plain plastic for high torque | printer |
| 16 | Energy-chain route | chain length, fill, channel, fixed-end connector | bought, printer |
| 17 | Game-piece guards | flat panels that close gaps larger than the game piece | saw |
| 18 | Spares and service sheet | spare rails, rollers, swap steps, fastener count, tool list | document |

Metal inserts matter for item 15: torque can turn a printed hex hole [round][fd-motion], after which nothing is
driven.

## (c) Mistakes an automated checker should catch

**Strength and support**
1. Arm, intake or climber supported only by a gearbox output shaft.
2. Motor stall or current-limit torque times ratio above the shaft, sprocket, key or planetary stage limit.
3. No mechanical hard stop, or a stop that loads the shaft instead of the frame.
4. Shaft with one bearing, or with three or more fixed bearings.
5. Long shaft or wide intake driven from one side only.
6. 1/16 in tube used for an outside rail, or bolted through without a crush block.
7. Bearing pressed in thin tube or polycarbonate with no retainer.
8. Printed part in tension across layers, or a printed block carrying elevator bearing loads.
9. Hole too close to an edge, bend or tube corner; polycarbonate cut away around a tube or rack.
10. Joint with rivets only, fewer than three fasteners, or all fasteners in one line.

**Fit and motion**
11. Shaft, spacer, bearing or bolt not retained axially.
12. Rivet grip range or bolt length wrong for the real stack.
13. Bolt heads, rivet heads or chain in the path of a moving part. Chain drawn at pitch diameter only.
14. Elevator with less than the minimum bearing spread at full height.
15. Odd link count, half link, non-stock belt length, or a chain run with no way to tension it.
16. Rope or wire rope over a sharp edge, or crossing a wire bundle.
17. Tensioner that reaches a sprocket within the travel.
18. Roller too slow for the drive speed, given the number of rollers and the object type.

**Whole robot**
19. CG too high or off centre in any pose used while driving.
20. Climber hook not above the CG.
21. Open gaps where a game piece can enter and jam.
22. Battery with a free direction, or no way out.
23. Outside mechanism with no flexible or replaceable part.

**Service and wiring**
24. Fastener with no straight tool path, or a nut no wrench can reach.
25. Gearbox that can only be removed by taking the robot apart.
26. Swappable module with no connector at its fixed end.
27. Connector inside a moving wire section, or an energy chain more than 60 % full.
28. Main breaker, SPARK controller or NEO encoder plug exposed to game pieces.
29. Threadlocker listed on a joint that touches polycarbonate.
30. Left and right parts that are nearly, but not exactly, the same.
31. Part that needs a machine the team does not own.

---

## Where elite practice does not transfer

| Elite practice | Why it does not transfer | What to do instead |
|---|---|---|
| Billet blocks and machined-down arm tubes ([2910][2910-mach]) | multi-setup CNC mill | bought bearing blocks, plain tube carriage |
| Pocketed 2x2x1/16 in frame ([1323][b1323-25]) | weight saving needs CNC; thin rails bend | 2x1x1/8 in, solid pan, fewer mechanisms |
| Formed sheet and U-plates ([2056][b2056-25]) | press brake | extruded angle, straight gussets, tube cross bars |
| Welded A-frame ([254][b254-25]) | no welding in this shop | bolted knee braces with gussets on both faces |
| Racks and sector gears cut in plate ([254, 2023][254-23-int]) | router accuracy | slapdown pivot with chain, bought rack |
| Custom bored or cut sprockets ([2910][2910-rod52]) | possible for small bores on the team's lathe, not for plate shapes | bought plate sprockets with bolt pattern |
| Exact centre distances with no tensioner ([2056][b2056-23]) | needs accurate holes | slots, cams, inline tensioners |
| Kraken gear ratios | different free speed and torque; 40 A behaviour differs | recalculate from output speed |
| 3-week full redesign ([2910][b2910-26b]) | staff and machine capacity | adjustable geometry, spare time in the plan |
| Fourth elevator stage ([1323][b1323-25]) | tolerance stack; NASA warns multi-stage is hard without slop | one or two stages |

**What does transfer:** tube hole patterns at a fixed pitch, dead axles, both-side drive through a cross shaft, inline
tensioners, solid belly pan as a shear panel, low ballast, printed crush blocks and covers, wiring planned in CAD,
written time targets, and testing until something breaks.

## Implications for the framework

1. **Store each rule as data** with value, range, unit, severity, status, confidence and source URL. Season-dependent
   rules (BMP-02, frame size, weight, battery) belong in the season package. Example, parsed with PyYAML:

   ```yaml
   rules:
     - id: ELV-01
       quantity: bearing_spread_at_full_extension
       unit: in
       warn_below: 8.0
       error_below: 5.0
       range_seen: [6.0, 12.0]
       status: provisional
       confidence: medium
       source: https://www.chiefdelphi.com/t/166515/233
     - id: INT-02
       quantity: roller_surface_speed_over_drive_speed
       applies_when: "opposed_rollers or not object_rolls"
       warn_below: 1.0
       range_seen: [0.9, 2.0]
       status: provisional
       confidence: medium
       source: https://www.chiefdelphi.com/t/472576/21
     - id: SHF-02
       quantity: shaft_torque_safety_factor
       error_below: 1.5
       formula: "0.1876 * s**3 * 0.577 * yield / (motor_torque_at_limit * ratio)"
       formula_units: SI
       status: calculated
       confidence: medium
   ```

2. **Let rules take context.** INT-01 and INT-02 differ only by roller arrangement and object type. The mechanism spec
   needs `rollers_per_side`, `object_rolls`, `current_limit_a`, `drive_free_speed` and `shaft_material`.
3. **Make current limit and hard stops required inputs** of every actuated generator. Without them the shaft and
   gearbox checks cannot run.
4. **Add a process capability profile.** Hole position error for a printed jig, hand drill and drill press decides
   whether an exact centre distance is allowed. Default: not allowed, so generators add an adjuster. Measure the team's
   own jigs early and replace the guess.
5. **Generate an adjuster by default** on every chain run, and an axial retainer on every shaft end.
6. **Compute CG for a list of named poses** (start, travel, intake, score, climb), not only the CAD home pose.
7. **Model service.** Each module should carry `swap_time_target`, a fastener list, tool access rays, an extraction
   direction and a connector. Print the result as a pit sheet.
8. **Treat fastener heads, rivet tails, chain envelopes and wire bundles as real solids** in the interference check.
   They are where the reported binding occurred.
9. **Ship a "copy level" flag** on patterns: `no_cnc`, `needs_bought_plate`, `needs_cnc`. Reject the last one.
10. **Encourage fewer mechanisms.** Report the count of powered joints and unique custom parts per robot.
11. **Drill jigs are high value.** Prioritise the tube jig, the gusset transfer jig and the belly-pan template.
12. **Plan electronics for 2027 as swappable parts.** FRCDesign already marks the roboRIO as
    [retired for 2027][fd-elec] in favour of SystemCore, so the electronics layout must read its parts from the catalog.
13. **Mark structural results as optimistic** unless chain, gear and joint flexibility are included (971's 10 Hz against
    4.2 Hz).

## Conflicts between sources

| Topic | Positions | Which we use, and why |
|---|---|---|
| Roller speed | 2 x ([golden rules][golden], [FRCDesign][fd-gold]); [1 to 2 x][old12]; about 1 x ([971][971-gear]); "doesn't hold" for sliding objects ([254, 2024][254-24-intake]) | Both, by context. The original post's own reasoning limits it to one roller and a rolling object |
| Outer tube wall | 1/16 in (254 2022, 1323) against 1/8 in (254 2025, 2056, FRCDesign) | 1/8 in. 254 bent 1/16 in rails and moved away from it |
| Chain adders | #25 +0.018 and #35 +0.012 in ([thread][adders], [NASA p. 87][nasa]) against #25 +0.012 and #35 +0.012 to 0.018 in ([post][chain-adj], [Spectrum][sp-ref]) | +0.018 for #25. Both versions are credited to the same lecturer, so one account has the pair swapped. A team that [tested real plates][adders-test] confirms 0.018 near 10 in centres and says it is wrong for much longer or shorter runs. For hand-drilled plates the adjuster matters more |
| Belts | subtract up to 0.060 in ([NASA p. 90][nasa] on a 254 feeder), 0.01 to 0.02 in ([FRCDesign][fd-fric]), or exact | Exact for anything that must hold position |
| Rivets | "perform poorly in shear" ([FRCDesign][fd-fast]) against 250 lbf each in shear and fine in groups ([engineer][swag]) | Rivets are normally loaded in shear, so the FRCDesign wording is too strong. Its rule of one bolt per joint is still cheap insurance |
| Thread pitch | FRCDesign calls 1/4-20 ["fine pitch"][fd-fast] | Wrong: 1/4-20 is the coarse (UNC) thread, 1/4-28 is the fine one. Do not copy that text |
| Intake example ratio | FRCDesign gives 16:1 x 12:48 as ["42:1"][fd-ipiv] | The product is 64:1 (calculated). Treat 30:1 to 42:1 as the advice and ignore the example |
| Belly pan | 1/16 in, 0.09 in, 1/8 in, plywood, pocketed or solid | Solid 1/8 in aluminum by default; low and heavy is useful and it needs no CNC |
| Polycarbonate | "good mix of stiffness and toughness" ([golden rules][golden]) against "poor fracture toughness" ([engineer][pc-frac]) | Both true. Plain plates with large margins work; racks, tabs and thin webs crack |
| Elevator rigging | continuous (254 2025, 2056, 1323) against cascade ([254 2023][254-23-casc], 2910, [FRCDesign][fd-elev]) | Cascade first for this shop. The no-CNC in-tube belt design is a good second generator |
| Counterbalance | wanted (2056, 971, Spectrum) against not needed with enough motors (2910) | Optional input, decided by holding current |
| Bolts per tube plug or gusset | [2 to 4 of 8 bolts is enough][fd-struct] for most uses; [some teams fill every hole][allholes] | Calculated load, with FRM-05 as the minimum |

## Unknown / could not verify

- **CAD measurements.** Onshape releases (for example [1690, 2025][1690-cad]) were found but not measured, because
  Onshape documents need a session. No value here is `measured_from_cad`.
- **Motors in the table of arm ratios** for 6328 2023 are not recorded; open the page before using it.
- **2910's "30 degree triangle"** construction is not defined in the binder.
- **Edge distance:** the Aluminum Design Manual was not opened. The polycarbonate value is an estimate.
- **Hex torsion factor 0.1876** is our own numerical result. Confirm it with a handbook before relying on small margins.
- **6061-T6 and 7075-T6 yield** came from Wikipedia. Use the mill certificate or vendor data for real shafts.
- **Hole accuracy** of printed drill jigs, hand drill and drill press: no source found. Must be measured in the shop.
- **Fatigue life, impact loads:** no measured FRC impact acceleration was found; the 5 to 20 g used in the rivet
  example is that engineer's own estimate.
- **Pit repair times** come from requirements and forum posts, not measured data.
- **2027 rules:** not checked in this track. All rule numbers are from 2026.
- **Teams with little usable material:** 1114's public library has strategy and drivetrain decks but no mechanism
  numbers. 1678's electrical slides opened, its mechanical folder was only partly explored. The 973/RAMP page
  required a sign-in, and the videos were not watched, so RAMP is not used as a source here. 1690's 2025 thread gave
  only elevator fit advice (from another team's mentor).
- **Sites that refused or failed:** swervedrivespecialties.com (HTTP 403), several 971 slide decks (sign-in needed),
  the WCP elevator bearing block page (404). citruscircuits.org refused at first and worked later.

[iss24]: https://www.chiefdelphi.com/t/most-common-issues-seen-on-robots-this-year/466119
[iss25]: https://www.chiefdelphi.com/t/most-common-issues-seen-2025/505274
[nasa]: https://robotics.nasa.gov/downloads/nasarap-rdc-v101.pdf
[5119]: https://www.chiefdelphi.com/t/419226/5
[revload]: https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/load-ratings
[rev-pc]: https://docs.revrobotics.com/ion-build/structure/polycarbonate-sheet
[neo]: https://docs.revrobotics.com/brushless/neo/v1.1
[vortex]: https://docs.revrobotics.com/brushless/neo/vortex
[n550]: https://docs.revrobotics.com/brushless/neo/550
[b254-25]: https://media.team254.com/2025/09/985607eb-2025-Tech-Binder-254.pdf
[b254-22]: https://media.team254.com/2022/10/8f2407a5-Team_254_Tech_Binder_2022.pdf
[b2056-23]: https://2056.ca/wp-content/uploads/2023/05/2023_Tech_Binder_OPR2056.pdf
[b2056-25]: https://2056.ca/wp-content/uploads/2025/05/OPR25-2056-Technical-Binder.pdf
[b2056-26]: https://2056.ca/wp-content/uploads/2026/10/OPR26-B-2056-Technical-Binder.pdf
[b1323-25]: https://drive.google.com/file/d/1Y2ooTZMBNoViMZ6R4wYOkom1mhIIqF-R/view
[b2910-25]: https://drive.google.com/file/d/1bjl1LJRS1vXOiLeVq6HdaQw0rmdQOUhk/view
[b2910-26]: https://drive.google.com/file/d/1jPf-aOGhz0dntoAgahFBgRhJiJv9rGpj/view
[b2910-26b]: https://drive.google.com/file/d/1r-6zR4afbr_BpeZfWwcM5XL1N74FjScI/view
[b4414-26]: https://2026.team4414.com
[b6377]: https://howdybots.org/wp-content/uploads/2025/03/2025-Howdy-Bots-Tech-Doc-FINAL.pdf
[r2026]: https://www.frcmanual.com/2026/robot-construction-rules-(r)
[fd-layout]: https://www.frcdesign.org/learning-course/stage1/1d/layout-sketch/
[fd-part]: https://www.frcdesign.org/learning-course/stage1/1d/part-modeling/
[fd-add]: https://www.frcdesign.org/learning-course/stage1/1d/adding-components/
[fd-pocket]: https://www.frcdesign.org/learning-course/stage1/1e/exercise3/
[fd-bump]: https://www.frcdesign.org/learning-course/stage1/1e/exercise4/
[fd-batt]: https://www.frcdesign.org/learning-course/stage1/1e/battery-mounting/
[fd-batth]: https://www.frcdesign.org/learning-course/stage1/1e/exercise1/
[fd-elec]: https://www.frcdesign.org/learning-course/stage1/1e/electronics/
[fd-torque]: https://www.frcdesign.org/learning-course/stage1/1b/torque-speed/
[fd-chain]: https://www.frcdesign.org/learning-course/stage1/1b/chain/
[fd-mat]: https://www.frcdesign.org/design-handbook/structure/materials/
[fd-fast]: https://www.frcdesign.org/design-handbook/structure/fasteners/
[fd-struct]: https://www.frcdesign.org/design-handbook/structure/structure/
[allholes]: https://www.chiefdelphi.com/t/434891/46
[fd-3dp]: https://www.frcdesign.org/design-handbook/structure/design-for-3d-printing/
[fd-motion]: https://www.frcdesign.org/design-handbook/power-transmission/motion-components/
[fd-ctrl]: https://www.frcdesign.org/design-handbook/design-writeups/designing-for-controllability/
[fd-fric]: https://www.frcdesign.org/learning-course/stage2/2a/friction-efficiency/
[fd-comp]: https://www.frcdesign.org/learning-course/stage2/2a/compression-wrap/
[fd-back]: https://www.frcdesign.org/learning-course/stage2/2b/backlash/
[fd-strength]: https://www.frcdesign.org/learning-course/stage2/2b/strength/
[fd-tens]: https://www.frcdesign.org/learning-course/stage2/2b/tensioning/
[fd-ipiv]: https://www.frcdesign.org/learning-course/stage2/2c/pivot/
[fd-robust]: https://www.frcdesign.org/learning-course/stage2/2c/robustness/
[fd-rollers]: https://www.frcdesign.org/learning-course/stage2/2c/rollers/
[fd-zombie]: https://www.frcdesign.org/learning-course/stage2/2c/zombie-axles/
[fd-gold]: https://www.frcdesign.org/learning-course/stage2/2c/intake-golden-rules/
[fd-elev]: https://www.frcdesign.org/learning-course/stage2/2d/introduction/
[fd-6328]: https://www.frcdesign.org/mechanism-examples/pivots/6328_2023_pivot/
[arms]: https://docs.google.com/document/d/1tM4ZC7u8cGZXgVHug5JB-oERwegBZtpu1gSVdkMn4v8
[971-gear]: https://www.spartanrobotics.org/_files/ugd/00c1f8_f848f39fd72f425099b1ab8dc88c84f0.pdf
[971-ctrl]: https://docs.google.com/presentation/d/1QY8OnDXh7evzpJ_myEY0pgWgCc_m0wPksJ-Ev_Mn2_Y
[971-dfs]: https://docs.google.com/presentation/d/13_EPKvP960yJRA8TQtkumqlv0I7YD5UT0RuVmrBBL1w
[golden]: https://www.chiefdelphi.com/t/440340/15
[old12]: https://www.chiefdelphi.com/t/162581/3
[254-24-intake]: https://www.chiefdelphi.com/t/472576/21
[254-roller]: https://www.chiefdelphi.com/t/472576/58
[254-span]: https://www.chiefdelphi.com/t/166515/233
[254-23-rail]: https://www.chiefdelphi.com/t/443167/28
[254-23-casc]: https://www.chiefdelphi.com/t/443167/34
[254-23-ballast]: https://www.chiefdelphi.com/t/443167/36
[254-23-int]: https://www.chiefdelphi.com/t/443167/68
[254-25-brace]: https://www.chiefdelphi.com/t/506115/53
[elev8]: https://www.chiefdelphi.com/t/363468/6
[1690-elev]: https://www.chiefdelphi.com/t/501057/23
[1690-cad]: https://www.chiefdelphi.com/t/501057
[nocnc-elev]: https://www.chiefdelphi.com/t/478210/1
[pla-block]: https://www.chiefdelphi.com/t/387978/2
[2358-arm]: https://www.chiefdelphi.com/t/508942/4
[2358-bind]: https://www.chiefdelphi.com/t/483265/15
[2358-rev]: https://www.chiefdelphi.com/t/483265/116
[6328-otb]: https://www.chiefdelphi.com/t/509595/210
[6328-2x]: https://www.chiefdelphi.com/t/509595/228
[6328-comp]: https://www.chiefdelphi.com/t/509595/227
[6328-shoot]: https://www.chiefdelphi.com/t/509595/250
[1678-roller]: https://www.chiefdelphi.com/t/437632/30
[1678-el]: https://docs.google.com/presentation/d/1-DVjD5Wltv7J6FQu2ITIwIhw0_XAaPpaNIXj_PpNbZc
[1114]: https://assets.simbotics.org/files/resources/2020-effective-first-strategies.pdf
[roller-wear]: https://www.chiefdelphi.com/t/442176/167
[1323-bump]: https://www.chiefdelphi.com/t/500435/26
[panda]: https://www.chiefdelphi.com/t/518811/1
[toggle]: https://www.chiefdelphi.com/t/406265/34
[2910-mach]: https://www.chiefdelphi.com/t/500310/13
[2910-rod52]: https://www.chiefdelphi.com/t/500310/52
[2910-rod]: https://www.chiefdelphi.com/t/500310/53
[2910-sprk]: https://www.chiefdelphi.com/t/500310/77
[2910-cam]: https://www.chiefdelphi.com/t/500310/94
[2910-7075]: https://www.chiefdelphi.com/t/500310/50
[2910-cg]: https://www.chiefdelphi.com/t/500310/96
[arm-rig]: https://www.chiefdelphi.com/t/500310/87
[arm-swap]: https://www.chiefdelphi.com/t/500310/88
[2910-seq]: https://www.chiefdelphi.com/t/436653/29
[2910-cb]: https://www.chiefdelphi.com/t/436653/65
[2056-ctrl]: https://www.chiefdelphi.com/t/437553/26
[2056-jack]: https://www.chiefdelphi.com/t/502550/30
[arm1072]: https://www.chiefdelphi.com/t/434891/35
[arm548]: https://www.chiefdelphi.com/t/434891/37
[fos]: https://www.chiefdelphi.com/t/434891/11
[swag]: https://www.chiefdelphi.com/t/434891/25
[swag2]: https://www.chiefdelphi.com/t/434891/47
[three]: https://www.chiefdelphi.com/t/434891/29
[rivet-cut]: https://www.chiefdelphi.com/t/434891/52
[hex7]: https://www.chiefdelphi.com/t/518014/7
[hex16]: https://www.chiefdelphi.com/t/518014/16
[hex19]: https://www.chiefdelphi.com/t/518014/19
[hex33]: https://www.chiefdelphi.com/t/518014/33
[hex43]: https://www.chiefdelphi.com/t/518014/43
[pc-frac]: https://www.chiefdelphi.com/t/518945/19
[buried]: https://www.chiefdelphi.com/t/518945/11
[pit]: https://www.chiefdelphi.com/t/472257/7
[tread]: https://www.chiefdelphi.com/t/473255/11
[vortex-shell]: https://www.chiefdelphi.com/t/442595/124
[adders]: https://www.chiefdelphi.com/t/386702
[adders-test]: https://www.chiefdelphi.com/t/366889/16
[chain-adj]: https://www.chiefdelphi.com/t/362948/3
[edge]: https://www.engineeringexpress.com/?p=21318
[al6061]: https://en.wikipedia.org/wiki/6061_aluminium_alloy
[al7075]: https://en.wikipedia.org/wiki/7075_aluminium_alloy
[wcp-std]: https://docs.wcproducts.com/welcome/frc-build-system/system-standards
[wcp-chain]: https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/sprockets-and-chain
[sp-dos]: https://spectrum3847.org/resources/dos-and-donts/
[sp-ref]: https://spectrum3847.org/resources/mechanical-reference/
[sp-print]: https://spectrum3847.org/resources/frc-3d-printing-guide/
[sp-tips]: https://spectrum3847.org/resources/inexpensive-build-tips/
