# 05. The 2027 FRC control system and robot electrical hardware

Research date: 2026-12-25. Companion data: `src/frccad/catalog/data/control-system.yaml` (59 components, each value with a source and a status).

**Everything here about what is legal in 2027 is provisional.** The 2027 game manual is published at Kickoff on January 9, 2027 ([FIRST, Dec 17, 2026](https://www.firstinspires.org/community-blog/2027-game-manual-updates)). Rule numbers below are from the [2026 manual, Team Update 22](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf) and will be renumbered.

## Summary: what matters for the framework

1. **Systemcore replaces the roboRIO.** FIRST says it is "the only legal main robot controller for use in official FRC events in 2027" ([Nov 17, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-on-sale-date-update)). Each FRC team gets one 4 GB unit in its Kickoff Kit ([Sept 23, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-pricing-and-availability)).
2. **Its outline and holes are known well enough to design a mount now.** The current CAD measures 135.5 x 71.5 x 28.62 mm, with four 4.5 mm holes at 128.0 x 64.0 mm. A #10-32 screw does not fit. Use M4 or #8.
3. **All its connectors point straight up from the top face.** The space above it must stay open for plugs and wire bends. A box-shaped outline alone will hide real collisions.
4. **It has only six signal ports (SmartIO), at 3.3 V.** Sensors on CAN are now the normal choice for a complex robot.
5. **A limit of 18 motors per robot is announced** ([Aug 31, 2026](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-1)). Four swerve modules use 8 of them.
6. **The power distribution devices stay the same.** The REV PDH, CTRE PDP and PDP 2.0 and AndyMark AMPD are listed for the 2027 system, and one new device is added ([WPILib hardware overview](https://frcdocs.readthedocs.io/en/latest/docs/controls-overviews/control-system-hardware.html)).
7. **The radio has no screw holes.** It needs a printed cradle or cable-tie slots, plus cable room at both short ends.
8. **REV parts sit on a 1/2 in hole grid. Most other parts do not.** Mounting plates and drill guides must come from each part's own hole pattern.

## 1. Systemcore

### 1.1 Confirmed by an official statement or by the current CAD

| Topic | Fact | Source and date |
|---|---|---|
| Role | Only legal main robot controller at official FRC events in 2027 | [FIRST, Nov 17, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-on-sale-date-update) |
| Makers | Core developed by FIRST with Raspberry Pi and Limelight Vision, with help from WPI, REV and Google; core parts made at the Sony plant in Wales | [FIRST, Nov 2024](https://community.firstinspires.org/introducing-the-future-mobile-robot-controller) |
| Price | 4 GB: $550. 2 GB: $450. FRC teams must use the 4 GB unit in 2027 | [FIRST, Sept 23, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-pricing-and-availability) |
| Availability | Orders opened Dec 3, 2026; shipping late December; enough stock for each team to order a spare. 2 GB sales start in 2027 | [FIRST, Dec 2, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-shipping-details), [Nov 17, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-on-sale-date-update) |
| Cables | Every unit ships with power input cables. Complete Molex SL cable kits will **not** be in the 2027 tote because of supply problems. The tote has the KitBot cables, CAN adapters and loose SL parts, without a crimper | same two posts |
| Outline | 135.5 x 71.5 x 28.62 mm; main lid height 23.18 mm | Measured from the [Limelight STEP](https://downloads.limelightvision.io/cad/SYSTEMCORE_SIMPLIFIED_STEP.step), file dated 2026-11-19 |
| Mounting | 4 plain through holes, 4.5 mm diameter, 128.0 x 64.0 mm apart | Same STEP; the [FIRST drawing, June 2025](https://community.firstinspires.org/systemcore-alpha-testing-first-wave) agrees |
| Cable behaviour | Keep 12.7 mm of free wire behind each connector; gold contacts are rated for 200 cycles | [Limelight cable specification, Rev 1](https://downloads.limelightvision.io/documents/systemcore_motioncore_cable_specifications.pdf) |
| Pneumatics, relays, servos | Systemcore is not designed to trigger relays or power servos | [FIRST, Oct 22, 2026](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-2) |

Connector positions, measured from the CAD. The origin is the centre of the body, X runs along the 135.5 mm side, and all connectors exit upward (+Z):

| Connector | Centre (mm) |
|---|---|
| Power input and "Bridge" port, Molex Micro-Fit+ 4-pin | (-38.17, 26.22) |
| USB-C (data only) | (-21.24, 28.34) |
| Five CAN ports, Molex SL 2-pin | y = 28.54; x = -4.91, 8.79, 22.49, 36.19, 49.89 |
| Six SmartIO ports, Molex SL 3-pin | block centred at (-28.75, -27.50), 44.85 mm long |
| Robot signal light, Molex SL 2-pin | (-59.75, -21.72) |
| Four USB-A | block centred at (25.21, -23.56) |
| Two I2C, Molex SL 4-pin | block centred at (55.86, -18.92) |
| Ethernet | (53.75, 6.30) |

The CAD has no labels. I matched the I2C, Ethernet and CAN positions to the port list by pocket size and count. Check them against a real unit.

### 1.2 Alpha or beta information

The only public electrical data sheet is the [alpha specification dated June 15, 2025](https://downloads.limelightvision.io/documents/systemcore_specifications_june15_2025_alpha.pdf). Treat these values as provisional for the production unit:

- Mass 215 g (0.475 lb).
- Input 5 to 26 V, surviving 4.5 to 35 V; 6 W idle, 40 W maximum.
- Five CAN FD buses at up to 8 Mbit/s, each with a built-in 120 ohm terminator.
- Six SmartIO ports for digital, PWM, addressable LED or quadrature signals and for 0 to 3.3 V analog. The sheet marks addressable LED and quadrature decoding as in progress or subject to change. They supply 3.3 V, and all SmartIO and I2C ports share 1 A. Signals tolerate 24 V.
- Four USB 3.0 ports sharing 2 A, one gigabit Ethernet port, a signal light output of 10 V nominal at 100 mA, and a built-in 400 Hz IMU.

Hardware changes after alpha: the separate power connector was removed, the CAN sockets became 2-pin Molex SL, and the inputs now have pull-up instead of pull-down resistors ([FIRST, Dec 8, 2025](https://community.firstinspires.org/control-system-update-first-tech-challenge-edition)).

Test-team guidance ([SystemcoreTesting repository](https://github.com/wpilibsuite/SystemcoreTesting)):

- Feed it straight from the battery-voltage distribution device, not from a regulator. 18 AWG wire is recommended.
- The I2C pin order differs from the roboRIO.
- Limelight published failure reports on storage and lock-ups in **beta** units. I found no such report about production units.

### 1.3 Software facts that affect hardware choices

- WPILib for 2027 removes relay, analog output, SPI, interrupt, counter, ultrasonic and direct servo support ([changelog](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)). Sensors that need SPI are out.
- REVLib 2027 beta supports Systemcore with SPARK MAX, SPARK Flex, SPARK Lite and Servo Hub, and takes a bus number for each device. CTRE Phoenix 6 also has a 2027 beta; its CAN FD support on Systemcore is labelled experimental ([SystemcoreTesting](https://github.com/wpilibsuite/SystemcoreTesting)). The team's NEO, NEO 550 and Vortex hardware therefore carries over.

### 1.4 Not established

- I found no production data sheet, production mass, vibration rating or plug height.
- I found no reliable statement on whether the A301 or servos count toward the 18-motor limit.

### 1.5 Other new 2027-era parts

| Part | Status |
|---|---|
| Motioncore (20-port expansion device) | Described for FIRST Tech Challenge, not as an FRC part ([Dec 8, 2025](https://community.firstinspires.org/control-system-update-first-tech-challenge-edition)). Price still open in [Sept 2026](https://www.firstinspires.org/community-blog/2026-systemcore-pricing-and-availability) |
| FIRST A301 actuator (38 x 28 x 81 mm, 30 W peak) | FIRST "plans" for it to be legal in FRC from 2027 ([Dec 9, 2025](https://community.firstinspires.org/introducing-the-first-a301)). Not on this team's motor list |
| REV SPARK Lite | Announced as legal ([Oct 22, 2026](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-2)); $60, "coming soon" ([REV](https://www.revrobotics.com/rev-11-3350/)). Not on this team's controller list |
| Thrifty Power Hub | Announced as a legal distribution device with 24 channels (same Oct 22 post) |
| Robot Radio V2 | Announced as legal (same post); see section 4 |

## 2. Announced 2027 rule changes

From the two FIRST previews ([part 1, Aug 31, 2026](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-1); [part 2, Oct 22, 2026](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-2)). FIRST calls them a draft.

- At most 18 motors per robot.
- No significant change to pneumatics for 2027. Changes for 2028 and later are being studied.
- CANivore may add CAN buses in 2027. From 2028 every bus must start at Systemcore.
- Relays are removed from the approved power regulating devices.
- Motor circuits must use off-the-shelf connectors; custom circuit-board connections are prohibited there.
- No heating or cooling of parts to gain an advantage.
- USB battery packs up to 100 Wh are allowed for cameras and computers.
- Talon, Talon SR and Victor SP controllers are removed. BAG and Mini-CIM leave the named motor list.
- Added: Littelfuse 185120 main breaker, Thrifty breakers, AndyMark Koors40 CAN controller, and more ways to power servos.

### 2026 rules to use as the baseline until Kickoff

| Subject | 2026 rule |
|---|---|
| Battery | One 12 V sealed lead-acid battery, 7.1 x 3.0 x 6.6 in with 0.1 in tolerance, 11.0 to 14.5 lb, 17 to 18.2 Ah (R601) |
| Battery holder | Must hold the battery in any robot orientation, including upside down (R606). Terminals fully insulated (R607) |
| Main circuit | 6 AWG or thicker; one SB connector pair; one 120 A breaker; one distribution device (R609) |
| Main breaker | Quickly reachable from outside; not behind a door, not next to moving parts (R612) |
| Inspection | Distribution device, its wiring and all breakers must be viewable (R613) |
| Controller power | Own unswitched output with 10 A protection and no other load (R615, written for the roboRIO) |
| Radio power | Own unswitched output with 10 A protection (R617). A VH-109 is fed from the distribution device through its RIO port, its 12 V input, or both (R616) |
| Wires per terminal | One (R618) |
| Motor controllers | One per breaker, at most 40 A (R621) |
| Radio position | Status lights visible to field staff (R708) |
| Signal light | One or two, visible from 36 in away from at least one side (R709) |
| Modification | No drilling or cutting of controller, distribution device, radio, breaker, light or battery (R710) |

## 3. Power distribution

Outer sizes and holes. All REV holes are 5.0 mm, which clears a #10 screw.

| Part | Length x width x height | Hole pattern | Mass | Price |
|---|---|---|---|---|
| [REV PDH](https://www.revrobotics.com/rev-11-1850/) ([drawing](https://www.revrobotics.com/content/docs/REV-11-1850-DR.pdf)) | 225.4 x 111.1 x 39.7 mm | 8.50 x 4.00 in | 1.14 lb | $250 |
| [REV Mini Power Module](https://www.revrobotics.com/rev-11-1956/) ([drawing](https://www.revrobotics.com/content/docs/REV-11-1956-DR.pdf)) | 85.7 x 47.6 x 29.5 mm | 3.00 x 1.50 in | 18 g printed, doubtful | $38 |
| [REV Radio Power Module](https://www.revrobotics.com/rev-11-1856/) ([drawing](https://www.revrobotics.com/content/docs/REV-11-1856-DR.pdf)) | 85.7 x 31.8 x 22.2 mm | two holes, 3.00 in apart | 41 g | $34 |
| [REV Pneumatic Hub](https://www.revrobotics.com/rev-11-1852/) ([specification](https://docs.revrobotics.com/ion-control/ph/specs)) | 4.375 x 1.875 x 0.750 in | 4.00 x 1.50 in | 74 g | $90 |
| [REV Servo Hub](https://www.revrobotics.com/rev-11-1855/) | 85.7 x 47.6 x 18.3 mm | 3.00 x 1.50 in | 44 g | $90 |
| [CTRE PDP 2.0](https://ctre.download/files/user-manual/PDP%202.0%20User's%20Guide.pdf) | 9.249 x 4.113 x 1.40 in (1.70 with breakers) | 8.750 x 3.620 in, 0.196 in holes | 1.20 lb | not found |

- **PDH channels:** 20 at up to 40 A, 3 at 15 A continuous, and 1 switched at 15 A. The levers are along both long sides, 10 per side, so wires need room on both sides. The battery input is at one short end. The input takes up to 4 AWG stranded wire, and a high-current channel takes up to 8 AWG ([specification](https://docs.revrobotics.com/ion-control/pdh/specs)).
- **Mini Power Module:** 6 outputs at up to 15 A each and 40 A in total. It passes battery voltage through and does not regulate it ([specification](https://docs.revrobotics.com/ion-control/mpm/specs)).
- **No thread-locking fluid** on PDH or Pneumatic Hub screws. REV warns that it damages the ABS case (same specifications).
- **Breakers trip slowly.** A REV ATO breaker at 135% of its rating trips after 70 s typically, and at 200% after 18 s typically ([data sheet](https://www.revrobotics.com/content/docs/REV-11-1860-1863-DS.pdf)). A stalled motor can be damaged long before that, so breakers do not replace software current limits.

### Battery, connector, main breaker

- **Battery (EnerSys NP18-12B):** 7.13 x 3.00 x 6.57 in to the top cover, 13.6 lb with 5% tolerance, 17.2 Ah, 13 milliohm ([data sheet](https://www.enersys.com/4a1436/globalassets/documents/product-documentation/genesis/np/amer/amer-en-rs-np_0625.pdf)). Terminals and lugs add height.
- **SB50 connector:** each half is 1.38 in wide and 0.63 in thick; a mated pair is 3.20 in long. Two 0.14 in holes, 0.75 in apart, let you fix one half to the robot. It accepts wire insulation up to 0.440 in across ([Anderson data sheet](https://powerwerx.azureedge.net/productattachments/ds-sb50.pdf)). One half is 1.89 in long, calculated as 0.89 + 0.75 + 0.25.
- **120 A breaker (Bussmann 185 series):** base 74 x 48 mm, 37 mm high, two 6.6 mm holes on a diagonal, 57 x 27 mm apart, 1/4-28 studs ([distributor catalogue, page 10](https://www.ionnic.com/videoproduct/index/download/id/141)). Third-party data: measure one before making a plate.

## 4. Radio, network and signal light

**VH-109 radio (V1 and V1.5).**

- Outline 4.525 x 2.126 x 1.181 in, about 0.4 lb ([drawing page](https://frc-radio.vivid-hosting.net/tech-specs/cad-files-and-drawings)). The CAD measures 117.2 mm long with the power connector.
- It has **no screw holes**. Each long edge has two cable-tie notches, 0.276 in wide and 3.031 in apart.
- It has network ports at both short ends; the power terminal is at one of them.
- The maker asks for a metal surface behind it as a heatsink, status lights facing out, 12 in of clear space on the other sides, no full enclosure, and not facing the floor ([mounting page](https://frc-radio.vivid-hosting.net/overview/mounting-your-radio)).
- FIRST says V1 and V1.5 stay legal outside China ([Oct 22, 2026](https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-2)).
- REV warns that connecting its Radio Power Module and the 12 V input together will damage the radio ([REV](https://docs.revrobotics.com/ion-control/rpm/rpm-compatibility-with-the-new-frc-radio)).

**Robot Radio V2.** It runs on 4.5 to 60 V, has gigabit on every port, and supports active power over Ethernet in and out ([West Coast Products documentation](https://docs.wcproducts.com/welcome/frc-build-system/electronics-and-pneumatics/miscellaneous)). I found no dimensions, mass or CAD. Do not reuse the V1 outline.

**Signal light.** The accepted parts in 2026 were 855PB-B12ME522 and am-3583. I could not open a maker's page for either, so dimensions are unknown.

**Ethernet switch.** One example that accepts 5 to 30 V is the Brainboxes SW-005: 106.6 x 100.8 x 25.8 mm, 0.132 kg ([product page](https://www.brainboxes.com/product/industrial-ethernet-switch/sw-005)). I found no FRC recommendation for it. It is large, so first check whether the radio ports are enough.

## 5. Sensors

| Part | Size | Mounting | Interface |
|---|---|---|---|
| [REV Through Bore Encoder V1](https://www.revrobotics.com/rev-11-1271/) ([drawing](https://www.revrobotics.com/content/docs/REV-11-1271-DR.pdf)) | 57.4 x 61.1 mm over the ears, 15.3 mm thick, 23 g | Two 5.0 mm slots, 2.00 in apart; 1/2 in hex bore | PWM 10 bit, 1025 us period; quadrature |
| [REV Through Bore Encoder V2](https://www.revrobotics.com/rev-11-3174/) ([drawing](https://www.revrobotics.com/content/docs/REV-11-3174-DR.pdf)) | 57.5 x 61.3 mm over the ears, 15.3 mm thick, 23 g | Same as V1 | PWM 12 bit, 1000 us period; quadrature |
| [REV MAXSpline Encoder](https://www.revrobotics.com/rev-11-9008/) ([drawing](https://www.revrobotics.com/content/docs/REV-11-9008-DR.pdf)) | 107.5 x 49.7 x 15.9 mm, 75 g | 10-32 holes on a 1.00 in pitch | PWM at 5 V, or CAN at 12 V |
| [CTRE CANcoder](https://ctre.download/files/user-manual/CANCoder%20User's%20Guide.pdf) | 1.059 x 0.856 in | Two 0.104 in holes, 0.586 in apart | CAN |
| [CTRE Pigeon 2](https://ctre.download/files/user-manual/Pigeon2%20User's%20Guide.pdf) | 1.770 x 1.770 x 0.510 in, 30.4 g | Two holes on a 1.140 x 1.140 in diagonal | CAN |
| [CTRE CANrange](https://ctre.download/files/user-manual/CANrange%20User's%20Guide.pdf) | 1.45 x 1.36 x 0.71 in | Two 0.13 in holes, 1.00 in apart | CAN, 3 m range |
| [Playing With Fusion SEN-36005](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/5602/SEN-36005.pdf) | 55.54 x 15.89 x 9.91 mm | Two holes, 49.19 mm apart | CAN, 4 m range |
| [LaserCAN bare board](https://github.com/GrappleRobotics/LaserCAN) | 25.0 x 25.0 x 5.2 mm | Two 3.2 mm holes on an 18.0 x 18.0 mm diagonal | CAN |
| [REV Magnetic Limit Switch](https://www.revrobotics.com/rev-31-1462/) | 41.5 x 15.0 x 17.0 mm | Two M3 holes, 32.0 mm apart | Digital |
| [REV Touch Sensor](https://www.revrobotics.com/rev-31-1425/) | 46.0 x 15.0 x 14.0 mm | Two M3 holes, 32.0 mm apart | Digital |
| [REV Color Sensor V3](https://www.revrobotics.com/rev-31-1557/) | 41.7 x 17 x 15 mm | Two M3 holes, 32 mm apart | I2C |
| [Adafruit 5 mm beam break](https://www.adafruit.com/product/2168) | unknown | unknown | Digital, up to 50 cm |

**Through Bore Encoder details for the CAD model.**

- The two versions are mechanically interchangeable but use different PWM constants.
- The drawings give a 31.1 mm clearance circle, which clears a flanged 1/2 in hex bearing. The mounting face is offset 2.0 mm.
- Measured from the STEP files, the slots run from 22.9 to 25.4 mm radius. They lie on a line 129 degrees from the direction in which the connector body points.
- V2 runs on 3.3 to 5 V, so it can use a SmartIO port's 3.3 V supply. Its JST-PH plug needs an adapter to Molex SL.

**navX2.** It is built to plug into the roboRIO's MXP port ([Kauai Labs](https://pdocs.kauailabs.com/navx-mxp/intro/technical-specifications/)), and WPILib has removed SPI for 2027. I found no Systemcore support statement. Prefer Pigeon 2 or the built-in IMU until someone confirms support.

**Beam breaks and limit switches.** The team has some, but the exact models are not known. Their dimensions must be measured.

## 6. Vision and coprocessors

| Part | Size | Holes | Supply |
|---|---|---|---|
| Limelight 4 | 80.11 x 48.11 x 29.46 mm; CAD depth 32.61 | 5.11 mm, 72.0 x 40.0 mm | 3.5 to 24 V, 12 W |
| Limelight 3G | 80.11 x 48.11 x 29.46 mm | 5.11 mm, 72.0 x 40.0 mm | 4.1 to 16 V, 4 W |
| Limelight 3 | 80.61 x 49.01 x 29.46 mm | 5.11 mm, 72.0 x 40.0 mm | 7 W |
| Limelight 3A | 72.11 x 48.11 x 16.80 mm | 5.11 mm, 64.0 x 40.0 mm | **4.1 to 5.75 V only**, USB-C |
| Limelight 2 and 2+ | 97.87 x 56.64 x 25.40 mm | 5.11 mm, 88.90 x 47.63 mm | not recorded |
| [Raspberry Pi 5](https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-mechanical-drawing.pdf) | 85 x 56 mm | 2.7 mm, 58 x 49 mm | not recorded |
| [Rubik Pi 3](https://thundercomm.s3.ap-northeast-1.amazonaws.com/uploads/web/rubik-pi-3/20251009/RUBIK+Pi+3+Datasheet+V1.2.3.pdf) | 100 x 75 x 24.6 mm | 2.7 mm, 58 x 49 mm, plus two more | 12 V, 3 A over USB-C power delivery |
| [Orange Pi 5](http://www.orangepi.org/html/hardWare/computerAndMicrocontrollers/details/Orange-Pi-5.html) | 100 x 62 mm, 46 g | unknown | 5 V, 4 A |
| [Orange Pi 5 Plus](http://www.orangepi.org/html/hardWare/computerAndMicrocontrollers/details/Orange-Pi-5-plus.html) | 100 x 75 mm, 86.5 g | unknown | 5 V, 4 A |

- Limelight sizes and supply come from the [Limelight comparison page](https://docs.limelightvision.io/docs/docs-limelight/getting-started/hardware-comparison). Hole patterns are measured from the STEP files linked in the data file.
- PhotonVision asks for a steady, regulated supply for coprocessors and recommends global-shutter cameras ([hardware page](https://docs.photonvision.org/en/latest/docs/hardware/selecting-hardware.html)). Battery voltage sags under load, so a coprocessor needs its own voltage converter in the parts list.

## 7. Wire: size, protection, bending

| Gauge | Largest breaker (2026 R622) | Outside diameter, thin-wall / general-purpose | Mass, lb per 1000 ft | Minimum bend radius (estimate) |
|---|---|---|---|---|
| 22 AWG | 5 A | 0.062 in / not listed | 3 | 0.37 in |
| 18 AWG | 20 A | 0.078 / 0.092 in | 8 | 0.55 in |
| 14 AWG | 30 A | 0.103 / 0.117 in | 16 | 0.70 in |
| 12 AWG | 40 A | 0.127 / 0.143 in | 24 | 0.86 in |
| 10 AWG | 40 A | 0.155 / 0.179 in | 39 | 1.07 in |
| 6 AWG welding cable | main circuit | 0.32 in | 135 | 1.92 in |

- Diameters and masses: [Southwire SPEC 50040](https://cabletechsupport.southwire.com/tile/53/spec/50040/?country=US); the 6 AWG row is from [Prysmian Carolprene](https://datasheet.prysmian.com/pdf/datasheet/en/382682/US00_W2_CAROLPRENE_WELDING_CABLE).
- **The bend radius is an estimate: 6 times the outside diameter.** It rests on a cable maker's general statement ([Tensility, via DigiKey](https://forum.digikey.com/t/tensility-cable-bending-radius/29660)) and on one 6 AWG welding cable whose sheet prints 6 x OD ([Caledonian](https://www.caledonian-cables.com/files/datasheet/Mining%20cable(icea&csa)/Portable%20Arc-Welding%20Cable%20600V/PORTABLE%20ARC-WELDING-1C6AWG-LUCY.pdf)). No FRC wire supplier page I opened gives a bend radius.
- WPILib recommends battery leads of at least 6 AWG and at most 12 in long, and says 84-strand and 259-strand cable is much easier to route than 19-strand (battery page in the [wpilib-docs repository](https://github.com/wpilibsuite/wpilib-docs)).
- **CAN:** Systemcore terminates its own end of each bus. One bus may end at the distribution device. Every other bus needs its own 120 ohm resistor at the far end (CAN page, same repository). REV sells a [terminator pack](https://www.revrobotics.com/rev-11-3324/) for $7.

## Implications for the framework

**Geometry**

1. Give each electrical component three separate shapes: the body, the plug volume, and the wire-bend volume. For Systemcore the last two sit above the top face. For the PDH they are on both long sides and one short end. For the radio they are at both short ends.
2. Use simple proxy shapes built from the YAML dimensions and keep vendor STEP files optional. The PDH STEP is 69.5 MB and my download of it did not complete within ten minutes.
3. Generate the electronics plate and its drill guide from each part's own `interfaces` entry. Do not snap everything to a 1/2 in grid: Systemcore, PDP 2.0, Limelight, Pigeon 2 and CANcoder all miss it.
4. Add a fastener check that compares hole and screw diameter. Systemcore (4.5 mm) must reject #10-32, although #10-32 is the team's default.
5. Provide a printed radio cradle generator with tie slots at 3.031 in, an open face for the lights, and a metal-backed option. Keep the V2 radio as a separate component with unknown dimensions so nobody places it by mistake.
6. Make the battery holder take the rule maximum (7.2 x 3.1 x 6.7 in) plus lug height, and hold it in every orientation.
7. Model the encoder mount with the two slots at 129 degrees and the 31.1 mm bearing clearance circle. Provide one mount for V1 and V2, and record the version so software uses the right constants.

**Validation rules** (each with a season and a "provisional" flag)

8. Motor count at most 18. Count powered motors in the assembly tree. Report A301 units and servos separately, because their counting is unknown.
9. Channel budget: one motor controller per breaker. With 18 motors a PDH has 2 of its 20 high-current channels left.
10. Dedicated channels: one for Systemcore and one for the radio, each with 10 A protection and nothing else connected.
11. Wire gauge against breaker rating, using the table in section 7.
12. SmartIO budget: six ports and 1 A at 3.3 V shared. A quadrature encoder needs two signal lines, so budget two ports (my reading of the one-signal port; confirm it). Suggest a CAN alternative when the budget is exceeded.
13. CAN topology: at most five buses, and each needs a terminator at its far end.
14. Access: a clear path from outside the robot to the main breaker, a line of sight to the signal light from 36 in, radio lights visible, breakers viewable.
15. Supply voltage: compare the feed with each device's range. This catches a Limelight 3A or an Orange Pi wired to battery voltage.
16. Forbid drilling or cutting in the listed control system parts.

**Data and process**

17. Build the season package as a 2026 baseline plus a set of provisional 2027 overrides. After January 9, 2027, review each override against the manual.
18. Keep the controller behind an interface (outline, holes, ports). Any change between this CAD and the shipped unit then touches one file.
19. Include wire mass. Ten feet of 6 AWG weighs about 1.35 lb by the table above.
20. When the team's Systemcore arrives, weigh it, measure plug heights, and check the connector map in section 1.1.

## Conflicts between sources

| Subject | Values | Trusted, and why |
|---|---|---|
| Systemcore height | 28.13 mm (alpha drawing and sheet) or 28.62 mm (CAD, Nov 2026) | CAD: newer, and the larger value is the safe envelope. The difference is one raised bezel |
| Systemcore sale date | Announced for November, moved to Dec 3, 2026 | The later FIRST posts |
| Systemcore cable kits | Announced in September, withdrawn from the tote on Nov 17 | The later post |
| Voltage at which outputs are disabled (brownout) | 6.0 V and 6.3 V in two places of the [alpha sheet](https://downloads.limelightvision.io/documents/systemcore_specifications_june15_2025_alpha.pdf); 6.75 V in the current WPILib brownout page ([repository](https://github.com/wpilibsuite/wpilib-docs)) | WPILib, because it is newer. The value can be set in software |
| WPILib wiring guide | The 2027 hardware page describes Systemcore; the step-by-step wiring guide still shows a roboRIO | The hardware page |
| PDP 2.0 size | 9.21 x 4.08 in (table) or 9.249 x 4.113 in (drawing), same manual | Drawing, because it also places the holes |
| PDH size | 225.4 x 111.1 mm (body) or 227.1 x 112.7 mm (over terminals) | Both are right. Use the larger one for collision checks |
| PDH minimum voltage | 4.7 V (specification) or 4.75 V (product page) | No practical difference |
| Mini Power Module mass | 18 g printed, but smaller REV modules weigh 41 g and 44 g | Not trusted: weigh one |
| Radio Power Module holes | "4x" printed, two drawn, two in the CAD | Two |
| Limelight 4 depth | 29.46 mm (page) or 32.61 mm (CAD) | CAD for clearance |
| MAXSpline Encoder width | 50.8 mm (product page) or 49.7 mm (drawing and CAD) | Drawing |
| CANdi thickness | 0.83 in (table) or 0.72 to 0.74 in (drawing) | Drawing for fit, table for clearance |
| 6 AWG cable diameter | 0.32 in (Prysmian), 0.305 in (Southwire) or 0.37 in (Caledonian) | Measure the team's cable |
| Battery capacity | 18 Ah in general use, 17.2 Ah on the data sheet | Data sheet |

## Unknown / could not verify

**Sites that refused automated access:** wcproducts.com shop, thethriftybot.com, andymark.com, store.ctr-electronics.com, the Limelight shop, studica.com, eaton.com, rockwellautomation.com and most arducam.com pages. The Grapple Robotics documentation site was unreachable. No attempt was made to get around these blocks.

**Still missing:**

- Systemcore: production mass, data sheet, plug heights, vibration rating.
- Robot Radio V2, Thrifty Power Hub, AMPD, original PDP, PCM: dimensions and hole patterns.
- Signal light: dimensions. A search-engine extract of the maker's page suggested 45 mm diameter, 72 mm height and a 22.5 mm hole. I could not open the page, so these are not in the data as values.
- Main breaker: a manufacturer's drawing and the mass.
- PDH: measurements from CAD. The dimensions used are from REV's drawing.
- Public STEP links and prices for the CTRE parts.
- navX2: dimensions and Systemcore support.
- Orange Pi boards: hole patterns and height.
- LaserCAN: case size and mass.
- Silicone-insulated wire: outside diameter and bend radius. This is the wire many teams use.
- The team's own beam breaks, limit switches, battery model and radio version.
- Whether A301 units or servos count toward the motor limit.
