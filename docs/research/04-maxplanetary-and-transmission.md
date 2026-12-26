# 04. MAXPlanetary and power transmission

Research date: 2026-12-25. Data file: [`src/frccad/catalog/data/planetary-transmission.yaml`](../../src/frccad/catalog/data/planetary-transmission.yaml) (93 component entries, 1,144 option rows). Every measured value and option row there has a status and a source.

## Summary: what matters for the framework

1. **MAXPlanetary is easy to model.** Each cartridge adds exactly 0.5 in. Lengths are 1.5, 2.0, 2.5 and 3.0 in for 0, 1, 2 and 3 cartridges. All five ratio cartridges share one outside shape. The ratios (2, 3, 4, 5, 9) are exact whole numbers.
2. **Not every stack is allowed.** REV publishes a chart by motor. For the Vortex and NEO, the highest approved ratio is 144:1. The chart assumes default SPARK current limits, and it does not yet cover the 2:1 cartridge.
3. **The torque numbers are failure loads, not working loads.** REV publishes static values where parts broke. It publishes no maximum input speed, no efficiency and no fatigue rating. The framework must add its own safety factor and mark efficiency as an assumption.
4. **The brake cartridge is mechanical.** It has no wires and no release command. Its working torque is 16.95 N·m, and REV says not to use it on long arms or flywheels.
5. **The output face has only four mounting holes, and they are not evenly spaced.** A mirrored plate will not fit.
6. **Belts come in fixed lengths, so centre distance is a result, not a free choice.** The belt formula in this report reproduces REV's own ratio plates to 0.0002 in.
7. **Belt length tolerance is larger than the centre-distance adjustments teams talk about.** Gates allows about ±0.009 to ±0.012 in of centre distance for common belt lengths. Hand-drilled fixed centres are therefore a gamble. Generate slots or an idler.
8. **RT25 belts have no published load rating.** The framework cannot check them automatically. HTD 5M can be checked with Gates tables.
9. **Store access was limited.** REV size lists and part numbers are complete, but many prices are ranges for a whole family. West Coast Products (WCP) size lists are complete but have no part numbers. Thrifty Bot, AndyMark and VEXpro lists are partial and marked `provisional`.

---

## 1. MAXPlanetary

Main sources: [kit page](https://www.revrobotics.com/maxplanetary-system-kit/), [load ratings](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/load-ratings), [mounting features](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/mounting-features), [build guides](https://docs.revrobotics.com/ion-build/build-guides/maxplanetary-gearbox-assembly).

### 1.1 Cartridges

| Ratio (exact) | Part number | Price | Mass | Static torque at that stage's output | Note |
|---|---|---|---|---|---|
| 2:1 | [REV-21-2140](https://www.revrobotics.com/rev-21-2140/) | $45 | 141 g | fails at 185 N·m | **Reverses the output direction.** Place closest to the motor. |
| 3:1 | [REV-21-2101](https://www.revrobotics.com/rev-21-2101/) | $32 | 155 g | held 290 N·m, no failure | |
| 4:1 | [REV-21-2102](https://www.revrobotics.com/rev-21-2102/) | $32 | 133 g | fails at 270 N·m | |
| 5:1 | [REV-21-2103](https://www.revrobotics.com/rev-21-2103/) | $32 | 138 g | fails at 240 N·m | |
| 9:1 | [REV-21-2129](https://www.revrobotics.com/rev-21-2129/) | $60 | 122 g | fails at 180 N·m | Place first. |
| 1:1 brake | [REV-21-2131](https://www.revrobotics.com/rev-21-2131/) | $100 | 154 g | working 16.95 N·m; static 1,200 N·m, no failure | See 1.5. |

The 1/2 in hex output socket [fails at 250 N·m](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/load-ratings). That is lower than the 3:1 and 4:1 cartridges, so behind those stages the hex output is the weak point.

REV warns on the same page that shock loads can break a gearbox even when the steady torque is allowed, and that a sideways (cantilever) load on the output shaft lowers the torque it can take.

### 1.2 Stack order and allowed stacks

- [Put the highest reduction closest to the motor](https://docs.revrobotics.com/ion-build/build-guides/maxplanetary-gearbox-assembly/neo-vortex).
- The 2:1 is the exception: REV says it should [generally go closest to the motor](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/load-ratings) because it is weaker.
- The [REV chart](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/load-ratings), read from its image, lists 33 stacks. The full table is in the YAML under `rev.maxplanetary-base-kit`.

| Result | Stacks, motor side first |
|---|---|
| Allowed for Vortex, NEO and NEO 550 | 3, 4, 5, 9; 3-3 (9), 4-3 (12), 5-3 (15), 4-4 (16), 5-4 (20), 5-5 (25), 9-3 (27), 9-4 (36), 9-5 (45); 3-3-3 (27), 4-3-3 (36), 5-3-3 (45), 4-4-3 (48), 5-4-3 (60), 4-4-4 (64), 5-5-3 (75), 5-4-4 (80), 9-3-3 (81), 5-5-4 (100), 9-4-3 (108), 5-5-5 (125), 9-5-3 (135), 9-4-4 (144) |
| Works, not recommended | 9-9 (81) for all three motors; 9-9-3 (243) for NEO 550 only |
| Not allowed for Vortex or NEO | 9-5-4 (180), 9-5-5 (225), 9-9-3 (243), 9-9-4 (324), 9-9-5 (405). NEO 550 may use 180 and 225. |

The chart assumes the [default current limit on the SPARK controller](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system/load-ratings). "Allowed" is therefore not proof against a stall. A [team reference guide](https://spectrum3847.org/resources/mechanical-reference/) lists 29.0 in-lb stall torque for the NEO 1.1. Multiplied by 125, with no losses, that is about 410 N·m, well above the 250 N·m where the output socket fails (calculated from a third-party motor value).

### 1.3 Size and assembly screws

Source: [kit page](https://www.revrobotics.com/maxplanetary-system-kit/) and [drawing REV-21-2100-DR](https://revrobotics.com/content/docs/REV-21-2100-DR.pdf). Height is 2.000 in and width 2.438 in. Length excludes the motor.

| Cartridges (count the brake) | Length | Side-hole row spacing | Two 10-32 assembly screws |
|---|---|---|---|
| 0 | 1.5 in | 0.5 in | 1/2 in |
| 1 | 2.0 in | 1.0 in | 1 in |
| 2 | 2.5 in | 1.5 in | 1-1/2 in |
| 3 | 3.0 in | 2.0 in | 2 in |
| 3 reductions + brake | 3.5 in (calculated) | not published | [2-1/2 in, not in the kit](https://www.revrobotics.com/rev-21-2131/) |

The base kit without shaft or cartridges weighs 261 g.

### 1.4 Mounting

- **Face:** four 10-32 tapped holes on a 2 in bolt circle. Measured from the [STEP file](https://revrobotics.com/content/cad/REV-21-2104.STEP) and checked against the [drawing](https://revrobotics.com/content/docs/REV-21-2104-DR.pdf): looking at the output face, the holes are at 0°, 135°, 180° and 315°. The drawing says "6x 10-32" because it also counts the two holes that hold the stack together.
- **Sides:** three 10-32 holes at 0.5 in pitch, top and bottom, on the output stage. The row sits [0.5 in behind the output face](https://revrobotics.com/content/docs/REV-21-2104-DR.pdf). The input stage has a matching row.
- **Output:** 1/2 in hex socket, 0.438 in deep. The shaft is held from behind by a 10-32 screw that [must go in before the stages are stacked](https://docs.revrobotics.com/ion-build/build-guides/maxplanetary-gearbox-assembly/shaft-retention-assembly).
- **Where they break:** teams on a [2026 durability thread](https://www.chiefdelphi.com/t/maxplanetary-durability/522225) report the output casting breaking at its mounting ears. Others there report no failures when the shaft has its own support and the gearbox is mounted from the side. This is third-party evidence.

### 1.5 Brake cartridge

From the [product page](https://www.revrobotics.com/rev-21-2131/):

- It works like a two-way sprag clutch. It locks whenever the input stops. It needs no wiring, air or servo.
- The motor must supply about 80 % of the load torque to release it.
- REV recommends the motor end for longest brake life. At the output end it protects the gears instead.
- REV does not recommend it for long lever arms, flywheels or launchers. It suggests climbs and elevators.
- One team [reported binding](https://www.chiefdelphi.com/t/brake-cartridge-more-like-break-cartridge-ahah-ahah-help/516355) because the input coupler did not seat fully in the brake (third party).

With the brake at the motor end, the load it feels is the output load divided by the reduction after it. Its limit at the gearbox output is then 16.95 N·m times that reduction, ignoring losses (calculated).

### 1.6 Motor inputs

| Motor | Part needed | Price | Note |
|---|---|---|---|
| NEO Vortex | [REV-21-2130 kit](https://www.revrobotics.com/rev-21-2130/) | $17.50 | Replaces the Vortex shaft. Some kits sold after November 2024 [need spacer REV-21-3249](https://docs.revrobotics.com/ion-build/build-guides/maxplanetary-gearbox-assembly/neo-vortex). |
| NEO 1.1 / 1.0 | 8 mm keyed coupler and input stage from the base kit | included | The V1 input stage holds the motor with only two screws. |
| NEO 2.0 | [REV-21-2147 kit](https://www.revrobotics.com/rev-21-2147/) | $15.25 | 15-tooth spline coupler plus V2 input stage. |
| NEO 550 | [REV-21-2117 kit](https://www.revrobotics.com/rev-21-2117/) | $6.50 | Press-fit adapter. |

Running with [no cartridge requires shortening the motor shaft](https://www.revrobotics.com/maxplanetary-input-couplers/) on a NEO 1.1, Falcon 500 or Kraken X60. The [V2 input stage](https://www.revrobotics.com/rev-21-2146/) costs $12.

### 1.7 Grease, efficiency and back-driving

- Cartridges are [greased and sealed](https://docs.revrobotics.com/ion-build/build-guides/maxplanetary-gearbox-assembly/neo-and-other-500-motors). If one needs more, REV recommends NLGI #2 molybdenum grease.
- I found no maximum input speed, efficiency figure or back-drive torque from REV, and no published test. A search of forum threads found only opinions.
- A team with a 125:1 direct-drive arm [reported 15 to 20 degrees of sudden play](https://www.chiefdelphi.com/t/excessive-backlash-maxplanetary-intermittent/496363) after overloads. A reply suggested a loose output shaft.

### 1.8 Related REV gearboxes

- **[MAX 90](https://www.revrobotics.com/rev-21-2120/)**, $95, 312.5 g. Fails at 180 N·m ±5 %, so it is often weaker than the planetary that drives it. REV recommends [greasing it at assembly and again as needed](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system).
- **[UltraPlanetary](https://www.revrobotics.com/rev-41-1600/)** for the NEO 550. The names are not the true ratios: "3:1" is [84:29, "4:1" is 76:21 and "5:1" is 68:13](https://docs.revrobotics.com/rev-crossover-products/ultraplanetary/cartridge-details). Cartridges [fail at 40 N·m](https://docs.revrobotics.com/rev-crossover-products/ultraplanetary/load-ratings). With a NEO 550, all two-stage stacks are allowed (up to 27.4:1), but at three stages only 24.3:1 and 30.4:1 are.
- The 1/2 in hex output for it is [REV-41-1620](https://www.revrobotics.com/rev-41-1620/), $10.50.

---

## 2. Belts and pulleys

### 2.1 What is sold

| Family | Pitch / width | Belt sizes (teeth) | Pulleys on 1/2 in hex | Coverage |
|---|---|---|---|---|
| [REV RT25](https://www.revrobotics.com/RT25-Belts-1/2in-Width/) | 6.35 mm / 12.7 mm | 32, 36, 40, then every 8 from 48 to 216 | [12T, 16T](https://www.revrobotics.com/RT25-Pulleys/); 24 to 64T by 8 on MAXSpline | complete, with part numbers |
| [REV GT2 3 mm](https://www.revrobotics.com/GT2-3mm-Pitch-Belts/) | 3 mm / 9 mm | 55, 85, 105, 120, 145, 184, 210, 270 | none; pinions for NEO and NEO 550 | complete |
| [WCP HTD 5 mm](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/belts-and-pulleys) | 5 mm / 9 and 15 mm | every 5 from 30 to 200, plus 44, 64, 104, then 210 to 300 (9 mm also 43, 53) | 15, 18, 20, 24, 30, 36T | complete, no part numbers |
| [WCP GT2 3 mm](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/belts-and-pulleys) | 3 mm / 9 mm | 45 to 130 by 5, 140 to 200 by 10 | 24, 36, 48, 60T | complete, no part numbers |
| [Thrifty Bot HTD](https://www.thethriftybot.com/products/single-sided-9mm-wide-htd-timing-belts) | 5 mm / 9 mm | 35 to 200 by 5, 210 to 300 by 10 | 18, 24, 30, 36T | provisional |
| [AndyMark HTD](https://andymark.com/products/9-mm-wide-5-mm-pitch-htd-timing-belts) | 5 mm / 9 and 15 mm | partial lists | 24T seen | provisional, partial |
| VEXpro HTD (resellers) | 5 mm / 9 and 15 mm | 60 to 250, partial | 18, 24, 30, 36T | provisional; a search extract showed [one reseller](https://www.rapidonline.com/70-3286) marking sizes discontinued, not confirmed on the page |

RT25, HTD and GT2 have different tooth shapes and pitches. Never mix them.

### 2.2 Geometry

With small pitch diameter `d`, large pitch diameter `D`, centre distance `C`, belt teeth `N` and pitch `p`:

- `d = teeth × p / π`
- `φ = asin((D − d) / (2C))`
- `N × p = 2C·cos φ + π(D + d)/2 + φ(D − d)`, with φ in radians. Solve for `C` by iteration. This is the exact form in the [Gates manual](https://www.gates.com/content/dam/documents-library/catalogs/light-power-and-precision-manual.pdf).
- Equal pulleys: `C = (N − teeth) × p / 2`.
- Teeth in mesh on the small pulley: `floor(teeth × wrap / 360)`, where `wrap = 180° − 2φ`.

**Check done.** REV's [ratio plates](https://docs.revrobotics.com/ion-build/motion/ratio-plates) are cut for 12:24 with 56 teeth, 16:48 with 72 and 16:64 with 80. The formula gives 4.7259, 4.8312 and 4.5973 in. The bearing bores measured in the three STEP files sit 0.2740, 0.1689 and 0.4028 in short of a 5.000 in grid position, which is the same answer within 0.0002 in. REV therefore uses the exact distance with nothing added.

### 2.3 Fit and tension

| Source | Advice |
|---|---|
| [WCP](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/belts-and-pulleys) | First stage: 0 to 0.003 in shorter than exact. Rollers and conveyors: 0.015 to 0.020 in shorter. |
| REV ratio plates | Exact distance. |
| [Gates](https://www.gates.com/content/dam/documents-library/catalogs/light-power-and-precision-manual.pdf) | Do not use fixed centres for power transmission. If you must, hold them within 0.002 to 0.003 in. |
| Gates, belt tolerance | Centre distance varies ±0.009 in for belts of 10 to 15 in, ±0.010 in to 20 in, ±0.012 in to 30 in, ±0.013 in to 40 in. |

WCP says HTD belts [need no tensioning or adjustment once set up](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/belts-and-pulleys), and REV's ratio plates are fixed centres too. Fixed centres are therefore normal in FRC, against the Gates advice. The Gates tolerance is larger than the WCP adjustment, so two belts of the same size can feel different on the same plate (my inference).

Gates starting tension per belt span for HTD 5M: 10 lb for 9 mm and 19 lb for 15 mm. The minimum is 8.1 lb and 13.5 lb.

### 2.4 Load capacity

All from the [Gates manual](https://www.gates.com/content/dam/documents-library/catalogs/light-power-and-precision-manual.pdf); fuller tables are in the YAML. Rated torque on the small pulley, HTD 5M, 9 mm wide, in lb-in:

| rpm | 14T | 18T | 24T | 36T | 48T | 72T |
|---|---|---|---|---|---|---|
| up to 200 | 19.0 | 25.7 | 36.9 | 63.1 | 94.5 | 145.7 |
| 1000 | 13.0 | 17.4 | 24.6 | 40.7 | 58.9 | 89.8 |
| 3000 | 10.0 | 13.3 | 18.5 | 29.7 | 41.5 | 60.5 |
| 5000 | 8.8 | 11.6 | 15.9 | 24.7 | 33.1 | 43.0 |

- 15 mm belts: multiply by 1.89.
- Belt length factor: 0.80 (70 to 87 teeth), 0.90 (88 to 110), 1.00 (111 to 168), 1.10 (169 to 218), 1.20 (longer).
- Teeth in mesh: full rating at 6 or more, ×0.8 at 5, ×0.6 at 4, ×0.4 at 3. Redesign at 2.
- Smallest recommended HTD 5M pulley: 14 teeth. The 11T and 12T pulleys FRC vendors sell are below this.
- Service factor: 1.5 to 2.0.

Gates writes these ratings for industrial drives, and none of the sources gives an FRC short-life version. I recommend using the result as a utilisation number, not as a breaking load.

---

## 3. Chain and sprockets

### 3.1 Chain data

Dimensions from the [Renold Jeffrey ANSI data sheet](https://www.renoldjeffrey.com/media/2395574/ansi-standard-roller-chain-renold-jeffrey.pdf). WCP loads from the [WCP docs](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/sprockets-and-chain).

| | #25 | #25H | #35 |
|---|---|---|---|
| Pitch | 0.250 in | 0.250 in | 0.375 in |
| Inside width | 0.122 in | 0.125 in (provisional) | 0.184 in |
| Roller or bushing | 0.130 in | 0.130 in (provisional) | 0.200 in |
| Plate height | 0.237 in | not found | 0.356 in |
| Width over pin | 0.359 in | about 0.354 in (provisional) | 0.472 in |
| Working load, Renold | 140 lbf | not listed | 480 lbf |
| Working load, WCP | 154 lbf | 209 lbf | 419 lbf |
| Weight | 0.09 lb/ft | 0.12 lb/ft (provisional) | 0.24 lb/ft |

### 3.2 Geometry

- `pitch diameter = pitch / sin(180° / teeth)`.
- Space needed around a sprocket: [pitch diameter + pitch](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/sprockets-and-chain). Use this for clearance checks, not the sprocket's outside diameter.
- Centre distance for `L` pitches, from the [REV docs](https://docs.revrobotics.com/duo-build/motion/sprockets-and-chain/sprockets-and-chain-advanced): `C = p/8 × [2L − (N+n) + sqrt((2L − (N+n))² − (8/π²)(N−n)²)]`. My solver gives 3.8073 in for REV's worked example, which states 3.807 in.
- Without a half link, `L` must be even.
- WCP suggests centres of 30 to 50 pitches and no more than 80.
- One [team guide](https://spectrum3847.org/resources/mechanical-reference/) adds 0.012 in to #25 centres and 0.012 to 0.018 in to #35 centres. No vendor confirms this.

### 3.3 Parts

- **[REV #25](https://www.revrobotics.com/ION-25-Sprockets/)**: on 1/2 in hex only 12, 16, 24 and 32T. On MAXSpline 24 to 72T.
- **[REV #35](https://www.revrobotics.com/ION-35-Sprockets/)**: on 1/2 in hex 9, 10, 11, 12, 16, 18, 20, 24T. MAXSpline 16 to 24T, and 28 to 80T by 4.
- **[WCP #25](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/sprockets-and-chain)**: on 1/2 in hex 12, 14, 16, 17, 18, then 20 to 36T by 2.
- **Half links**: WCP sells [them for #25, #25H and #35](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/sprockets-and-chain/chain-accessories). #25 and #25H use different links.
- **Turnbuckles**: [REV #25](https://www.revrobotics.com/rev-21-2617/) adjusts 0.75 in. WCP's Spartan tensioners [must not run around a sprocket](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/sprockets-and-chain/chain-accessories), so they suit arms that turn less than a full loop.

---

## 4. Gears

- FRC spur gears are 20 DP with a [14.5° pressure angle](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/gears). `pitch diameter = teeth / 20`, `outside diameter = (teeth + 2) / 20` in inches.
- **[REV, 1/2 in hex](https://www.revrobotics.com/20DP-Gears-0.5-Hex/)**: 14T and 15T (spaced as 16T), 16T, 18 to 68T by 2, 72T, 80T. All 4140 steel, 0.375 in face, 0.5 in overall.
- **[WCP, 1/2 in hex](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/gears)**: 18 to 84T by 2 in aluminum, 16 to 38T in steel, plus pocketed versions.
- **Pinions are a trap.** Small pinions are cut oversize to make them stronger. REV's [10T, 11T and 12T all have a 0.600 in pitch diameter](https://www.revrobotics.com/neo-pinions/); 13T and 14T both have 0.700 in. Use the real tooth count for ratio and a separate "spacing" count for centre distance.
- WCP sells 12T and 14T pinions in [two spacing versions each](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/gears).
- **Clearance:** WCP recommends adding 0.0015 to 0.003 in to the gear centre distance. With a 14.5° pressure angle, 0.003 in adds about 0.0016 in of backlash at the pitch line (calculated: `2 × ΔC × tan 14.5°`).
- No vendor publishes tooth load ratings.

---

## 5. Shafts, bearings and retention

**Shaft.** REV's [rounded hex](https://www.revrobotics.com/.5in-Rounded-Hex-Shafts/) is 7075 aluminum, 0.5 in across flats with corners turned to 13.75 mm. It fits hex bearings and 13.75 mm round bearings. Cut lengths run from 1 to 12 in with 10-32 threads in both ends; 36 in stock is untapped. REV says the 36 in stock [may need a #21 drill before tapping](https://docs.revrobotics.com/ion-build/motion/shafts-spacers-collars).

**Tolerance.** No vendor publishes one. [Forum measurements](https://www.chiefdelphi.com/t/hex-shaft-rev-vs-vex-vs-andymark/167316) put AndyMark hex at 0.496 to 0.499 in and quote a VEX drawing at 12.8 mm (0.504 in). WCP also sells an ["oversized" 1/2 in hex](https://docs.wcproducts.com/welcome/frc-build-system/hardware-and-tools/hardware).

**Large tube shafts.** REV MAXSpline (47 in, 1 in bore), WCP SplineXL and WCP HXL (1-1/8 in rounded hex) do not fit each other.

**Bearings.** The common size is 1.125 in outside diameter with a flange.

| Part | Bore | OD | Flange OD | Width | Source |
|---|---|---|---|---|---|
| REV-21-1915 | 1/2 in hex | 28.575 mm | 31.115 mm | 7.94 mm | [measured from STEP](https://revrobotics.com/content/cad/REV-21-1915.STEP) |
| REV-21-1916 | 13.75 mm | 28.575 mm | 31.115 mm | 7.94 mm | [measured from STEP](https://revrobotics.com/content/cad/REV-21-1916.STEP) |
| REV-21-3197 | 13.75 mm | 25.4 mm | 27.0 mm | 7.14 mm | [product page](https://www.revrobotics.com/ION-Bearings/) and drawing |

REV gives no load ratings. AndyMark lists [700 lbf dynamic, 500 lbf static and 32,000 rpm](https://andymark.com/products/1-2-in-hex-id-1-125-in-od-shielded-flanged-bearing-fr8zz-hexhd) for a hex bearing of the same size (read from a search extract, so provisional). For turrets and arms, [WCP X-contact bearings](https://docs.wcproducts.com/welcome/frc-build-system/hardware-and-tools/hardware) come from 1 in to 10 in bore.

**Retention.**

- [10-32 shaft end screws](https://www.revrobotics.com/10-32-Shaft-End-Screws/) with 17 mm heads. They need only a tapped shaft end.
- [Shaft collars](https://www.revrobotics.com/Shaft-Collars-0.5in-Hex-Bore/): 6.35 mm wide aluminum or 12.7 mm wide nylon.
- [Hex spacers](https://www.revrobotics.com/.5in-Hex-Shaft-Spacers/) in 1/16, 1/8, 1/4 and 1/2 in.
- Retaining rings need a groove, which means lathe work or a [pre-grooved WCP shaft](https://docs.wcproducts.com/welcome/frc-build-system/hardware-and-tools/hardware).

---

## Implications for the framework

1. **Model a planetary as input stage + list of cartridges + output stage.** Compute ratio, length, mass, screw length and direction from that list. Flip the direction when a 2:1 is present.
2. **Check stacks against the chart, not only the torque numbers.** Return `allowed`, `not_recommended`, `not_allowed` or `no_data`. A stack with a 2:1 is `no_data`. Also reject any order that is not highest reduction first.
3. **Then check torque at every stage.** Use motor torque at the configured current limit × ratio so far. Compare it with that stage's failure load divided by a safety factor. Include the hex socket at 250 N·m and MAX 90 at 180 N·m. Make the safety factor a visible team setting, since no source gives one.
4. **Block the brake cartridge on arms and flywheels** unless a person overrides it. Place it first. Never generate wiring or code for it.
5. **Give the MAXPlanetary face pattern as four explicit points**, not "N holes on a circle". Add a test that a mirrored plate fails. Prefer side mounting on 1x2 tube, and add an outboard bearing to support the output shaft.
6. **Search belts by catalogue.** For a target ratio and approximate centre distance, list real pulley and belt pairs, solve for centre distance, and rank them. Record `exact_centre_distance` and `adjustment` as separate numbers.
7. **Give every belt and chain an adjustment method**: slotted motor mount, idler or turnbuckle. A fixed centre should be allowed only when the user accepts the risk. Slots should cover at least the Gates tolerance for that belt length.
8. **Report belt utilisation against Gates tables for HTD 5M.** Warn above 100 %. For RT25, report "no vendor rating" instead of a pass.
9. **Warn on fewer than 6 teeth in mesh** and on HTD pulleys under 14T.
10. **Store two tooth counts for gears:** `teeth` and `spacing_teeth`. Take the version from the part number.
11. **Do not design gear meshes that depend on hand-drilled holes.** This shop has no CNC. A 0.003 in target is not realistic with a drill. Use planetary cartridges for reduction, then belt or chain with adjustment. If a gear mesh is needed, print the plate or a drill jig and confirm with a test piece.
12. **Use chain clearance diameter for collision checks**, and count chain in pitches. REV's ratio-plate page counts "28 links" for 56 pitches, so the word "links" is ambiguous.
13. **Make hex bores in printed parts adjustable.** Use a per-printer clearance setting, and never assume 0.500 in exactly.
14. **Default catalogue:** REV for MAXPlanetary, RT25, sprockets, gears, shaft and bearings, because part numbers and STEP files are complete. WCP for HTD 5M sizes, once someone adds part numbers.
15. **Filter on status.** Do not put `provisional` rows on an order list without a person checking them.

## Conflicts between sources

| Topic | Values | Which to trust |
|---|---|---|
| #25 working load | Renold 140 lbf; WCP 154 lbf | 140 lbf. It is lower and from a chain maker. |
| #35 working load | Renold 480 lbf; WCP 419 lbf | 419 lbf if using WCP chain. It is the lower value for the chain actually sold. |
| #25 strength | Renold 780 lbf minimum; [ISC](https://isccompanies.com/wp-content/uploads/2017/01/Roller-Chain-Standard-Sizes-Chart_Web.pdf) 875 average; WCP 1,058 average | Different definitions. Use working load. |
| MAXPlanetary order | "Highest first" against "2:1 closest to motor" | Follow the 2:1 rule when a 2:1 is used; it is specific to that part. |
| Number of ratios | The [REV overview](https://docs.revrobotics.com/ion-build/motion/maxplanetary-system) says "three" cartridges in one place and five in another | Five. All five have product pages. |
| WCP equal-pulley formula | [Printed](https://docs.wcproducts.com/welcome/frc-build-system/belts-chain-and-gears/belts-and-pulleys) as (belt T − pulley T) / 2 | Missing "× pitch". Use the formula in 2.2. |
| REV 60T GT2 pulley | [Drawing](https://www.revrobotics.com/content/docs/GT2-Timing-Belt-Pulley-DR.pdf) says 2.26 in and 55.4 mm | 57.3 mm, from 60 × 3 / π. |
| WCP SplineXL aluminum gears | Two docs pages list different sizes | Unresolved. Marked in the YAML. |
| Fixed belt centres | Gates says avoid; WCP says no adjustment needed | Gates for loaded drives. |
| REV #25 16T mass | Double sprocket 15 g, single 21 g | Likely swapped. Weigh one. |

## Unknown / could not verify

- MAXPlanetary: maximum input speed, efficiency, backlash, back-drive torque, fatigue life, output bearing rating, and allowed stacks with the 2:1.
- A standalone STEP file for the Vortex input kit. `REV-21-2130.STEP` returns 404; REV links a full Vortex assembly instead.
- RT25: load rating, minimum pulley size and tension.
- Gear and sprocket tooth strength from any FRC vendor.
- Load ratings for REV and WCP bearings, including X-contact.
- Across-flats tolerance of 1/2 in hex from any vendor.
- WCP part numbers and prices. The store returned 429, then 403, so I stopped.
- Complete Thrifty Bot, AndyMark and VEXpro lists. The first two rate-limited requests (429) and vexrobotics.com returned 403. Those rows come from search extracts and resellers.
- 15 mm belt list from Thrifty Bot.
- #25H plate height and exact overall width.
- UltraPlanetary four-stage charts exist but were not copied into the YAML.

**Checks run:** YAML parses with `yaml.safe_load`; ids are unique; categories, statuses and source keys were validated by script. The three REV ratio plates and REV's chain example were used to test the geometry formulas. MAXPlanetary parts were measured from STEP files. No physical part was measured.
