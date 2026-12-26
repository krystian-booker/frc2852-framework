# Season rules: 2026, 2025 and what is known about 2027

Retrieved 2026-12-25. The machine-readable version is in [seasons/](../../seasons), one folder for each year.
Values read in a FIRST document carry the status `manufacturer_verified`, meaning "read in the document of
the issuing authority". Values computed here are marked `calculated`, and values measured in a CAD file are
marked `measured_from_cad`. Everything about 2027 is `provisional` unless it says confirmed.

## Summary: what matters for the framework

1. **There is no 2027 manual yet.** It is released at Kickoff on
   [January 9, 2027 at 12:00 PM Eastern](https://www.firstinspires.org/resources/library/frc/season-materials).
   FIRST has not published a 2027 number for bumpers, weight, perimeter, height, extension, field size or
   AprilTags. The 2027 season package must stay provisional and say so in every report.
2. **Three 2027 decisions already change designs:** a
   [maximum of 18 motors](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-1),
   [Systemcore as the only legal main controller](https://www.firstinspires.org/community-blog/2026-systemcore-on-sale-date-update),
   and [no relays and no servos powered from the controller](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-2).
3. **Size limits are the rules that change every year.** From 2025 to 2026 the perimeter went from 120 to
   110 in, the starting height from 42 to 30 in and the extension from 18 to 12 in. Two rules appeared that
   had no 2025 counterpart: one extension direction at a time (R106) and a 30 in height limit for the whole
   match (R107). The rules engine must accept a limit that exists in one season and not in another.
4. **Bumper numbers were stable, bumper coverage was not.** The zone (2.5 to 5.75 in), padding (2.25 in),
   hard-part limit (1.25 in) and total depth (4.0 in) are equal in both seasons. In 2026 one large gap
   became legal, which allows an intake through the bumper.
5. **Every dimension has two values:** the nominal one in the manual and the checklist one with 0.25 in
   tolerance applied. The manual asks teams to design to the nominal value.
6. **Many checks depend on the pose.** Starting, stowed, driving and extended configurations are judged by
   different rules, so a rule check needs named configurations, not one static assembly.
7. **Team Updates replace the manual in place** at the same address, twice a week in build season. Intake
   can be partly automated, but a person must approve each changed rule.
8. **R303 affects this project directly.** Designs and software made before Kickoff may only be used if their
   source files were public before Kickoff.

## 1. The 2026 robot rules (REBUILT)

Source for the whole section unless another link is given: the
[2026 game manual](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf), footer
"Version: TU22", 166 pages. "p" is the page number in the footer. An asterisk in the manual marks an
evergreen rule, one "expected to go relatively unchanged from season to season" (p10).

### 1.1 Size, configuration and weight

| Rule | Controlling phrase | Page | Program can check it |
|---|---|---|---|
| R101* | "comprised of fixed, non-articulated structural elements"; protrusions up to 0.25 in are ignored | 78 | yes |
| R102* | "no part of the ROBOT shall extend outside the vertical projection of the ROBOT PERIMETER" at the start | 78 | yes |
| R103* | "The ROBOT weight must not exceed 115.0lb" | 78 | partly |
| R104 | "ROBOT PERIMETER greater than 110.0in (2.794m) and may not be more than 30in (76.2cm) tall" | 79 | yes |
| R105 | "may not extend more than 12in (30.48cm) beyond the vertical projection" | 79 | yes |
| R106 | not "in more than one direction (i.e. over more than 1 side of the ROBOT) at a time" | 79-80 | yes |
| R107 | "may not extend such that their total height exceeds 30.0in" | 81 | yes |
| R108 | extensions may not lift the bumpers out of the bumper zone | 81 | partly |
| R408* | "with BUMPERS must not exceed 135.0lb" | 90 | partly |
| I103* | everything brought to inspection "may not exceed 150.0lb" | 116 | partly |

How to read these rules:

- **Perimeter.** The manual says to wrap a string round the outermost parts "at the BUMPER ZONE" and pull it
  taut (p78). In geometry that is the convex hull of a horizontal slice through the fixed structure. A
  U-shaped frame therefore has a straight perimeter across its open side.
- **Weight.** R103 excludes the bumpers, the battery with its half of the Anderson connector and wire, and
  event-supplied location tags (p79). The program needs three totals: robot, robot plus bumpers, and
  everything inspected.
- **One direction at a time.** The allowed space beyond a side is a rectangle bounded by lines perpendicular
  to that side, also on an octagonal robot
  ([Q&A 122](https://firstfrc.blob.core.windows.net/frc2026/FRC2026REBUILT-QandAExport.pdf)). A round section
  "is considered to have an infinite number of sides" (p79), so nothing may extend over it.
- **During a match** G413 (p67) turns R105, R106 and R107 into a MAJOR FOUL. It excuses visible damage,
  momentary motion, and flex "within 1.5in of the ROBOT PERIMETER".
- **Largest square robot.** 110 / 4 = 27.5 in per side, or 35.5 in over 4.0 in bumpers (`calculated`).

### 1.2 Bumpers

| Rule | Requirement | Nominal | At inspection | Page |
|---|---|---|---|---|
| R401* | gaps between segments | under 1.25 in | under 1.5 in | 85 |
| R401* | one larger gap allowed if each side of each corner keeps | 5.0 in of bumper | 4.75 in | 85 |
| R402* | foam depth | at least 2.25 in | at least 2.0 in | 86 |
| R402* | foam height | at least 4.5 in | not listed | 86 |
| R402* | backing height | at least 4.5 in | at least 4.25 in | 86 |
| R403* | total depth from perimeter | at most 4.0 in | at most 4.25 in | 88 |
| R404* | hard parts from perimeter | at most 1.25 in | at most 1.5 in | 88 |
| R404* | foam beyond hard parts | at least 2.0 in | not listed | 88 |
| R405* | zone that must be filled | 2.5 to 5.75 in from floor | 2.75 to 5.5 in | 89 |
| R406* | corner foam, measured diagonally | at least 2.25 in | at least 2.0 in | 89-90 |
| R412* | number height and stroke | 3.75 and 0.5 in | 3.5 and 0.25 in | 91 |

The nominal column is from the manual. The inspection column is from the
[2026 inspection checklist](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026FRCInspectionChecklist.pdf).
The manual explains the difference: dimensions "are nominal and will be measured during inspection with a
tolerance of 0.25in" and teams should "reserve the tolerance for unexpected deviation" (p85).

Other bumper requirements:

- **Structure.** "Any vertical cross section of the BUMPER must include parts A, B, and C": padding, backing
  and cover (R402, p86). Corners and segment ends are exempt. The [Q&A export](https://firstfrc.blob.core.windows.net/frc2026/FRC2026REBUILT-QandAExport.pdf)
  confirms that a hard part without padding inside the large gap is not legal (Q2, Q74).
- **Foam.** Solid pool noodles or backer rod, solid closed-cell polyethylene of 1.5 to 3.0 lb/ft3, solid
  closed-cell EVA of 2.0 to 6.0 lb/ft3, or foam floor tiles (p86). Hollow noodles are not on the list.
- **Attachment.** "A rigid fastening system", not hook-and-loop, tape or cable ties (p87). Removal by 2
  people in under 5 minutes is a guideline in a blue box, not a limit (R410, p91).
- **Corners.** Overlapped, wrapped and mitred foam under one cover are legal. Two separately covered segments
  that meet in a mitre are not (Figure 8-10, p90).
- **Movement.** No part of a bumper may move during a match and none may be electrical (R409, p91).
- **Wedges.** R407 (p90) gives no number. Q&A 4 accepts the rounding of a 2.5 in noodle and warns that larger
  radii "are likely to invite increased scrutiny".

A worked stack: 0.75 in plywood plus a 2.5 in noodle is 3.25 in deep. That leaves 0.75 in below the 4.0 in
limit and 0.5 in below the 1.25 in hard-part limit (`calculated`). Those materials are on the
[2027 KitBot shopping list](https://www.firstinspires.org/community-blog/2026-kitbot-shopping-list-for-2027),
which is a hint about 2027 bumpers but not a rule.

### 1.3 Cost and fabrication

- **R301*** (p82): "No individual, non-KOP item or software shall have a Fair Market Value (FMV) that exceeds
  $600 USD." This is per item. No limit on total robot cost was found in the manual.
- **R302*** (p84): "MAJOR MECHANISMS, as defined in I101, created before Kickoff are not permitted."
- **R303*** (p84): earlier designs and software are "only permitted if the source files (complete information
  sufficient to produce the design) are available publicly prior to Kickoff."
- **R201*** (p81): traction devices may not have features that damage the carpet. **R202*** (p81): no sharp
  edges. **R203*** (p81-82): no hazardous materials, and the list includes lead "whether encapsulated or not".

### 1.4 Motors, controllers and power

| Rule | Requirement | Page |
|---|---|---|
| R501* | Listed motors "in any quantity". NEO is REV-21-1650 or REV-21-1653, NEO 550 is REV-21-1651, NEO Vortex is REV-21-1652 | 92-93 |
| R502* | "may not have more than 4 propulsion motors". Swerve steering motors do not count | 94 |
| R504* | Listed controllers only. SPARK Flex is REV-11-2159, SPARK MAX is REV-11-2158 | 95 |
| R505* | "shall control 1 and only 1 electrical load" unless Table 8-2 says otherwise | 95-96 |
| R601* | One 12 V sealed lead acid battery, 17 to 18.2 Ah, 7.1 x 3.0 x 6.6 in with 0.1 in tolerance, 11.0 to 14.5 lb | 96-97 |
| R606* | The battery must not come loose "in any arbitrary orientation" | 98 |
| R609* | 6 AWG main wire, one 120 A breaker, one distribution device (REV PDH is REV-11-1850) | 98 |
| R610* | One circuit per protected connector pair | 99 |
| R611* | Frame isolated, more than 120 ohm | 99 |
| R612* | Main breaker "quickly and safely accessible from the exterior" | 99 |
| R613* | Distribution device, wiring and breakers "visible for inspection" | 100 |
| R621* | Motor controller: up to 40 A and one per breaker. Servo Hub: up to 20 A | 101-102 |

Minimum wire size by breaker (R622, p102-103): 31 to 40 A needs 12 AWG, 21 to 30 A needs 14 AWG, 6 to 20 A
needs 18 AWG, and 5 A or less needs 22 AWG. PWM outputs need 26 AWG and signal circuits 28 AWG. A larger
AWG number is a thinner wire, so the comparison runs "backwards".

### 1.5 Control system and pneumatics

- R701* (p104): one roboRIO or roboRIO 2.0. This ends in 2027.
- R702* (p104): one VH-109 radio. R708* (p106): its lights must be visible. R709* (p106): one or two signal
  lights visible from 36 in away on at least one side.
- R802* (p109): purchased pneumatic parts rated for at least 125 psi, or 70 psi after the regulator.
  R806* (p111): one onboard compressor of at most 1.1 cfm. R807* (p112): at most 120 psi stored.
  R808* (p112): at most 60 psi working pressure through one primary regulator.

### 1.6 Robot rules changed by Team Updates in 2026

Read from the
[combined Team Updates](https://firstfrc.blob.core.windows.net/frc2026/Manual/TeamUpdates/REBUILT_TeamUpdate-Combined.pdf).

| Update | Date | Robot rules touched |
|---|---|---|
| TU00 | Jan 10 | List of evergreen changes: R203, R205, R304 (removed), R401, R402, R406, R409, R412, R501, R504, R505, R601, R609 and others |
| TU01 | Jan 13 | R501, R502, R621 |
| TU02 | Jan 16 | R106, R404, R409 |
| TU03 | Jan 20 | R106, G415, G416 |
| TU06 | Jan 30 | G413 |
| TU07 | Feb 3 | R615, R617 |
| TU09 | Feb 10 | R904 |
| TU11 | Feb 17 | R402 (every vertical section needs padding, backing and cover), R601 |
| TU13, TU14 | Feb 24, 27 | R106, G413 (flex exception), G415, G416 |
| TU16, TU17, TU19 | Mar 10, 17, 31 | G415, G416, G417 (robot-to-robot contact) |

R106, the newest geometric rule, was edited three times. R402 changed five weeks after Kickoff. A robot that
passed in January must be checked again after each update.

## 2. The 2025 robot rules (REEFSCAPE) and how they differ

Source: the [2025 game manual](https://firstfrc.blob.core.windows.net/frc2025/Manual/2025GameManual.pdf), 164
pages, section 8 at version V11. Update dates are from the
[combined 2025 Team Updates](https://firstfrc.blob.core.windows.net/frc2025/Manual/TeamUpdates/TeamUpdate-Combined.pdf),
TU00 to TU21.

| Topic | 2025 | 2026 |
|---|---|---|
| Perimeter (R104) | 120 in, p78 | 110 in, p79 |
| Starting height (R104) | 3 ft 6 in = 42 in, p78 | 30 in, p79 |
| Horizontal extension (R105) | 1 ft 6 in = 18 in, p78 | 12 in, p79 |
| One direction at a time | no such rule | R106 |
| Height limit after the start | no such rule | R107, 30 in |
| Robot weight (R103) | 115 lb, p78 | 115 lb |
| With bumpers (R408) | 135 lb, p88 | 135 lb |
| Bumper gaps (R401) | only gaps under 1.25 in, p84 | the same, plus one large gap |
| Bumper zone, foam, depth | 2.5 to 5.75 in, 2.25 in, 4 in, p84-86 | the same |
| Pool noodles (R402) | "hollow or solid", p84 | solid only |
| Bumper movement (R409) | "must not be articulated", p88 | also no moving or electrical parts inside |
| Motors, propulsion limit | any quantity, 4, p89-91 | the same |
| Main breaker, wire sizes | 120 A, same table, p96 and 101-102 | the same |
| Possession | 1 CORAL and 1 ALGAE (G409), p66 | no limit on FUEL after the MATCH starts (5.10, p32); 8 may be preloaded (p43) |

The comparison supports the design choice of one engine and one data file per season. It also shows two traps.
First, a rule can be absent, which is not the same as unknown. Second, G-numbers move: "keep your bumpers low"
was G414 in 2025 and G410 in 2026, so the key must be the season plus the number.

## 3. How Team Updates are issued

Both manuals describe the same process
([2026, section 1.8, p11](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf)):

- **When.** TU00 at Kickoff. Then "each Tuesday and Friday, starting on the first Tuesday after Kickoff and
  ending on the Tuesday prior to Week 1 events". Then each Tuesday until the week after the last District
  Championship. They are generally posted before 5 pm Eastern on the
  [Season Materials page](https://www.firstinspires.org/resources/library/frc/season-materials).
- **Format.** Additions are highlighted in yellow and deletions are struck through. Plain text extraction
  loses both marks, so the old and new words run together. We saw this in the TU13 text of G413.
- **The manual itself.** The PDF is replaced at the same address with a new footer version. The 2026 file was
  replaced again on May 7, 2026 while its footer still said TU22, the update of April 21. Compare file
  hashes, not only version labels.
- **Q&A.** Answers "do not supersede the text in the manual" (p11). For 2027 the Q&A opens January 13 at noon
  Eastern. Answers explain a rule, and sometimes lead to an update.
- **Order of authority.** The rule text wins over the blue box, and the blue box and headline are only help
  (p9-10). Imperial numbers win over metric ones. The Lead Robot Inspector decides at the event (section 9).

### Proposed intake process

1. A scheduled job downloads the manual, compares its SHA-256 hash with the stored one, and archives each new
   file with its date. It runs on Tuesday and Friday evenings, and also on other days because of silent
   re-posts.
2. A script extracts the text, splits it by rule number and lists the rules whose text changed.
3. A person opens the update PDF, which shows the highlights, and edits the season YAML. The change records
   the new quote, parameters, page and `updated_by`.
4. A test confirms that every quote in the YAML still appears on its cited page. We ran such a test on the
   2025 and 2026 rules in our file and every quote was found on its page.
5. All example robots are validated again. The report lists each result that changed because of the update.
6. Q&A answers are added as notes on the rule, with the question number and date.

## 4. What FIRST has published about 2027 (BIOCORE)

### Confirmed

- **Game and date.** BIOCORE presented by Haas, part of the FIRST CANOPY season
  ([game and season page](https://www.firstinspires.org/programs/frc/game-and-season)). Kickoff is January 9,
  2027 at noon Eastern, and the manual encryption code is released then.
- **Controller.** "Systemcore is the only legal main robot controller for use in official FIRST Robotics
  Competition events in 2027" ([November 17, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-on-sale-date-update)).
  Each team gets a 4 GB unit in the Kickoff Kit. Spares cost
  [$550, or $450 for 2 GB](https://www.firstinspires.org/community-blog/2026-systemcore-pricing-and-availability).
- **Carpet.** The same as in 2026 ([carpet post](https://www.firstinspires.org/community-blog/2026-carpet-sales-open)).

### Announced, but not final

FIRST calls these a "rough draft of rule changes". Sources are the rule preview
[part 1 (August 31, 2026)](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-1),
[part 2 (October 22, 2026)](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-2)
and [2027 Game Manual Updates (December 17, 2026)](https://www.firstinspires.org/community-blog/2027-game-manual-updates).

| Change | Source | Effect on us |
|---|---|---|
| "Maximum of 18 motors". About 10% of 2026 teams would have been affected | part 1 | Swerve uses 8, so 10 remain (`calculated`) |
| Relays removed | part 2 | None planned |
| Systemcore cannot power servos. REV Servo Hub, REV Servo Power Module, goBILDA 3125-0001-0001 and Studica 75006 are legal | part 2 | Each servo needs one of these |
| COTS connectors required, no custom PCB connections on motor circuits | part 2 | Bill of materials check |
| New: REV SPARK Lite, Koors40 CAN, Littelfuse 185120 breaker, Thrifty PowerHub (24 channels), VH-109 V2 radio | part 2 | Catalog entries |
| Removed: original Talon, Victor SP. BAG and Mini-CIM only on a breaker of 20 A or less | part 1 | None |
| CANivore legal in 2027, that rule removed in 2028 | part 1 | None |
| No heating or cooling for advantage | part 1 | No chilled motors or breakers |
| USB batteries up to 100 Wh without voltage or current limits | part 1 | Co-processor power |
| No significant pneumatics changes | part 1 | 2026 pressures are a fair assumption |
| "Spirit of the rule" wording for some rules, "many rules remaining definitive and objective" | manual updates | Some rules cannot pass automatically |
| One scoring element type, holding limit "more than one" | [scoring element post](https://www.firstinspires.org/community-blog/2026-pre-orders-for-2027-scoring-elements) | Size and mass unknown |

FIRST also says it is considering "potential shifts in allowed robot power, component cost, and actuator
limits", which may affect future seasons (part 1).

**Systemcore dimensions.** The alpha unit is 135.5 x 71.5 x 28.13 mm and 215 g with five CAN-FD ports
([alpha specification](https://downloads.limelightvision.io/documents/systemcore_specifications_june15_2025_alpha.pdf)).
The production unit has [different power and CAN connectors](https://www.firstinspires.org/community-blog/control-system-update-first-tech-challenge-edition).
Use the alpha size only as a `provisional` placeholder.

## 5. Fields, AprilTags and game pieces

### 5.1 2026

- **Size.** 317.7 x 651.2 in ([manual](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf), p18).
  There are two field builds: welded 317.69 x 651.22 in and AndyMark 316.64 x 650.12 in
  ([dimension drawings](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf)).
- **Elements that size a robot.** TRENCH opening 50.34 in wide and 22.25 in high (p25). The
  [acceptance checklist](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-acceptance-welded.pdf)
  allows 22.0 to 22.5 in, so use 22.0 in for clearance. BUMP 73.0 x 44.4 in and 6.513 in high (p25). HUB
  opening 41.7 in at 72 in height (p23). TOWER rungs of 1.66 in diameter at 27, 45 and 63 in (p27).
- **CAD.** [STEP file, 35.7 MB](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/FE-2026-rev-rebuilt-playing-field.step).
  Onshape, Fusion and drawing links are on the
  [playing field page](https://www.firstinspires.org/resources/library/frc/playing-field). build123d opened
  the STEP file in 5.3 s with Z up, the origin at field centre and the carpet at zero (`measured_from_cad`).
- **AprilTags.** 32 tags of family 36h11, IDs 1 to 32, on 10.5 in panels (p33). Centre heights: HUB 44.25 in,
  TOWER and OUTPOST 21.75 in, TRENCH 35 in (p34-35).
- **FUEL.** Foam ball of 5.91 in diameter and 0.448 to 0.500 lb, am-5801 (p32-33). The
  [scoring element whitepaper](https://www.firstinspires.org/hubfs/blog/frc/2026-scoring-element-whitepaper-am.pdf)
  measured a mean of 216 g over 210 balls.

### 5.2 2025

- **Size.** 26 ft 5 in x 57 ft 6 7/8 in ([manual](https://firstfrc.blob.core.windows.net/frc2025/Manual/2025GameManual.pdf), p19),
  which is 317 x 690.875 in (`calculated`).
- **CAD.** [STEP in a zip, 6.8 MB](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025Field-STEP.zip).
  It opened in 4.0 s, but its vertical axis is Y, not Z (`measured_from_cad`).
- **AprilTags.** 22 tags of family 36h11 (p35-36).
- **CORAL.** Schedule 40 foam-core PVC pipe, 11 7/8 in long, 4 in inside and 4.5 in outside diameter, 1.1 to
  1.8 lb, am-5601 (p33).
- **ALGAE.** Rubber ball, 16.25 in with 1/4 in tolerance, am-5602 (p34). The manual gives no mass, and Team
  Updates admit two types that differ in texture, weight and size.

### 5.3 AprilTag layout files

WPILib publishes the layouts as JSON in the [allwpilib repository](https://github.com/wpilibsuite/allwpilib),
one per field build. The format changed for 2027. In release v2026.2.1 the origin is the blue right corner.
On the main branch the files moved to `fields/`, the keys were renamed, and
[the origin is the field centre with +X toward the blue wall](https://github.com/wpilibsuite/allwpilib/blob/main/fields/README.md).

## Implications for the framework

1. **Season packages are data.** One YAML file per season with rules, field and game pieces. The core has no
   season number in it. A limit is one of three things: a number, "no limit this season", or "unknown". An
   unknown limit makes the check unresolved, never passed.
2. **Compute the perimeter from geometry.** Slice the fixed structure between 2.5 and 5.75 in above the floor,
   drop protrusions up to 0.25 in, take the convex hull, and use its length and its sides for R101 to R106.
   Do not use the nominal frame size.
3. **Give every robot named configurations:** starting, driving, and each extended pose. Check R102 and R104
   in starting, R405 while driving, and R105 to R107 over the full range of joint motion.
4. **Build a bumper generator with its own checks:** coverage intervals along the hull, a vertical section
   test along each segment, diagonal corner foam, perpendicular depth, and zone fill. Offer one front gap as a
   parameter that a season can forbid. Design to nominal values and report the margin to the checklist value.
5. **Keep a mass ledger with tags.** Tag bumpers, battery, main leads and swappable mechanisms, then compute
   the 115, 135 and 150 lb totals. List every part with unknown mass next to the total.
6. **Keep a motor census.** Record a role for each motor (propulsion, steering, mechanism, servo) so the
   limit of 4 and the limit of 18 come from the same list. Report "18 excluding servos" and "including
   servos" until FIRST says which counts.
7. **Check the electrical bill of materials,** not only shapes: motor to controller, controller to breaker,
   breaker to wire gauge, circuits to channels, and part number to legal list.
8. **Do not overclaim.** In our file 25 of the 47 rules recorded for 2026 are fully checkable by a program,
   18 partly and 4 not at all. Visibility and access rules (R612, R613, R708, R709) can use ray casting, but
   a person confirms them. Add a `nature` field (objective or spirit) for 2027.
9. **Plan for two fields.** Store welded and AndyMark sizes, and use the least favourable acceptance value for
   clearances, such as 22.0 in for the TRENCH.
10. **Normalise field CAD.** Each season entry needs an axis and origin transform, because 2025 is Y up and
    2026 is Z up. Do the same for AprilTag files, whose origin moved.
11. **Publish before Kickoff.** To rely on this framework and its mechanism generators on the 2027 robot under
    a rule like R303, the team needs the sources publicly available before January 9, 2027 at noon Eastern.
    Whether R303 returns unchanged is not known. The team must decide this.
12. **Use planning values until Kickoff.** The YAML holds the stricter of the 2025 and 2026 limits, marked
    `estimated` and kept apart from the rules: 110 in perimeter, 30 in height, 12 in extension, 115 lb, no
    large bumper gap. Delete them at Kickoff.

## Conflicts between sources

| Conflict | What we trust and why |
|---|---|
| Bumper values in the manual and the checklist differ by 0.25 in | Both. The checklist states that the tolerance is applied. Design to the manual |
| The 2026 manual footer says TU22 (April 21), the file date is May 7, 2026 | The file, identified by its hash. We do not know what changed |
| The 2026 introduction to section 9 (p115) cites R402 for height and R408 for cross section | The rules themselves. R405 is the zone and R402 the construction |
| The 2025 checklist cites R407 for the weight with bumpers | The manual, which uses R408 |
| Field sizes: manual 317.7 x 651.2 in, AndyMark drawing 316.64 x 650.12 in | Both. They are two builds, and the manual describes the welded one |
| FUEL diameter: 5.91 in in the manual and CAD, 5.93 to 6.01 in for preliminary samples in the whitepaper | The manual as nominal. Give intakes margin for larger balls |
| A301 motor: FIRST [planned it for the 2027 season](https://www.firstinspires.org/community-blog/introducing-the-first-a301) in December 2025. The October 2026 device list omits it, and an account titled REV Robotics [wrote on Chief Delphi](https://www.chiefdelphi.com/t/525524) that it is held back for FRC | Treat it as not available. No FIRST page confirms this |
| Unofficial 2027 numbers, for example at [learnfrc.org](https://learnfrc.org/2027) and in the community mock game ["BeforeCore"](https://www.chiefdelphi.com/t/525009) | Neither. They are not FIRST documents and must not enter the season data |

## Unknown / could not verify

- 2027 bumper, weight, perimeter, height and extension limits, field size, field CAD and AprilTags. The
  address that follows the pattern of earlier manuals returned "not found" on 2026-12-25.
- Whether servos, linear actuators or the compressor count toward the 18 motors.
- Size, mass and material of the 2027 scoring element, and the exact holding limit.
- Production dimensions, mass, mounting holes and part number of Systemcore. The Limelight CAD page was not
  opened.
- Which 2027 rules will use the "spirit of the rule" wording, and whether rule numbers stay the same.
- Mass of the 2025 ALGAE. The AndyMark product pages refused our requests.
- Foam type and spring rate of the 2026 FUEL.
- What changed in the manual file of May 7, 2026.
- We read the figures for bumpers on page 90 but did not inspect every figure in the two manuals.
