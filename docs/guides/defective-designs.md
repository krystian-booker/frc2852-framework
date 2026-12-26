# Designs with a fault on purpose

**Never build one of these.** Each file in `designs/defects/` is a good design with one mistake planted in it. They
prove that `frc-cad validate` finds the mistakes that cost a team days. They also show what a report looks like when
something is really wrong.

```sh
uv run frc-cad validate defects/thin_wire                    # exit code 1, and one error
uv run frc-cad validate defects/thin_wire --set fault=false  # the same design without the fault: no errors
uv run frc-cad validate defects/gearbox_over_torque --set current_limit_a=53  # follow the report's advice
uv run frc-cad render defects/inaccessible_battery           # see it
```

`tests/test_defects.py` checks three things for every row below: the named check reports the fault and says how to
cure it, no other check reports an unrelated error, and the design without the fault has no errors.

## What is caught

| Design | The fault | The check, and what it says |
|---|---|---|
| `misaligned_bearings` | One bearing hole of a roller is 0.8 mm out of place | `structure.bearing-holes`: "the centre of roller/end_bearing is 0.80 mm from the centre of its hole in left_plate" |
| `unsupported_shaft` | A gearbox shaft carries a belt with no plate or bearing at its outer end | `power.shaft-support`: "drive_gearbox/output_shaft is held by 1 fixed bearing". `power.retention` adds what can slide off the open end |
| `impossible_belt` | A 125 tooth belt on shafts that were placed for 130 | `power.belt-length`: "drive_belt is too short", and the centre distance that would fit |
| `not_sold` | A 130 tooth belt from a maker whose list has no 130 | `power.belt-length`: "rev.gt2-3mm-belt is not sold with 130 teeth. Use one of 85, 105, 120, 145" |
| `wrong_bolt_circle` | Gearbox holes on a 1.875 in circle, where the gearbox has 2 in | `structure.hole-alignment`: "1.59 mm out of line". `fastening.holes` calls the same holes too small: move them, do not drill them larger |
| `intersecting_parts` | A brace runs through the edge of the roller's wheels | `geometry.interference`: "roller/wheel1 and front_brace share space", and how deep |
| `too_little_thread` | 3/8 in gearbox screws through a 1/4 in plate | `fastening.engagement`: "3.0 threads in drive_gearbox/base_kit. 5 are wanted" |
| `inaccessible_battery` | A brace 2 in above the battery | `robot.access`: "upright_brace is in the way at every pose". `electrical.battery-removal` says so too |
| `mid_travel_collision` | An arm is clear when up and when level, and hits a brace in between | `motion.travel`: "upright_brace hits arm/arm_plate_left during travel (arm_angle 7.6 to 73.3 deg)" |
| `missing_hard_stop` | An intake with no block at the bottom of its travel | `motion.hard-stops`: "nothing stops deploy at its upper limit of 114.859 deg" |
| `gearbox_over_torque` | 81:1 where 9:1 was enough, on the same 80 A limit | `power.planetary-torque`: "a jam puts 107 N-m on the output shaft; it may carry 71 N-m". It gives the current limit that is safe |
| `cnc_pocket` | A plate with a milled pocket | `manufacturing.process`: "needs cnc mill, which the team cannot do" |
| `print_too_large` | A 315 mm printed tray | `manufacturing.print-size`: "too big to print. Split it into pieces that bolt together" |
| `hole_near_edge` | A hole 0.15 in from the edge of a plate | `manufacturing.hole-edge`, and the least distance that is safe |
| `not_in_stock` | A shelf in 3/8 in polycarbonate | `manufacturing.stock`: "this sheet is not on the rack", and what is |
| `thin_wire` | 14 AWG wire behind a 40 A breaker | `rules.power`, 2026 R622: "needs 12 AWG or thicker" |
| `too_many_motors` | 19 motors on a 2027 robot | `rules.motors`, 2027-P01: "the number of motors is 19; the maximum is 18" |
| `over_extension` | An arm that reaches 13.2 in past the frame | `rules.extension`, 2026 R105: "the maximum is 12.00 in, so 1.22 in too much" |

## What is not caught yet

These gaps were found by planting faults. Look for them by hand. The tests hold each one as an expected failure,
so the day a check learns to find it, the test says so.

- **A part that nothing fastens.** The plate of `not_fastened` lies on a tube with no screw, and `validate` has no
  word about it: it counts a part that touches another as held. A gearbox with no screws gets only a warning about
  its empty holes. After every `mount`, ask what holds the part: `fasten`, `rivet` or a shaft.
- **A bought part that is no longer made.** `discontinued_part` uses a NEO V1.1, which REV has discontinued, and
  `validate` says nothing about it. `uv run frc-cad bom defects/discontinued_part` does: read its buying list.
- **Wire that is too thin, in a design that names no season.** The rule comes from the season, so without one the
  wire is not checked, and the report does not say so. Give `Design(..., season=2026)`.
- **An arm that breaks the extension limit only while it passes from one named pose to another.** The report has a
  warning, not an error, and says that software prevents it. It cannot, because the arm has to go that way.

## Adding one

1. Start from a design that has no errors, and change one thing. Edit the finished parts, as these files do, or
   pass another number.
2. Give `design` a parameter `fault: bool = True`.
3. Add a row to the table in `tests/test_defects.py` and one here.
4. If the fault is not caught, do not bend the test. Mark it `xfail`, write it down here, and tell the person: a
   check that is missing is the best thing this folder can find.
