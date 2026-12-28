# 09 - Manufacturing and engineering data

Researched 2026-12-25. The machine-readable data is in [data/manufacturing.yaml](../../src/frccad/catalog/data/manufacturing.yaml) (55 components, 309 option rows). Every number below has a source link, or is marked *calculated* or *estimated*.

## Summary: what matters most for the framework

1. **Use one main hole size: #9 (0.196 in).** It is the tight clearance hole for a 10-32 screw ([AndyMark structure standards](https://docs.andymark.com/frc-build/getting-started/structure/frc-structure-standards)) and it sits at the top of the 3/16 rivet hole range, 0.192-0.196 in ([Marson catalogue](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/5880/a3862.pdf)). The #7 hole (0.201 in) used on much bought tube is above the rivet maker's maximum. The framework should track "bolt hole" and "rivet hole" separately, even when both are drawn at 0.196.
2. **Thin aluminium threads are the weak link, not the screw.** A 10-32 alloy screw carries at least 3800 lb ([Unbrako](https://unbrako.com/images/downloads/engguide.pdf)). The same screw tapped into 1/8 in 6061-T6 pulls out at about 506 lb by the NASA formula (*calculated*). Prefer a nut, a rivet nut or a thick nut strip over a tapped tube wall.
3. **Tube alloy must be a required field.** Minimum yield is 35 ksi for 6061-T6 and 16 ksi for 6063-T5 and T52 ([Aluminum Association Table 12.1](https://www.aluminum.org/sites/default/files/2022-12/Table_12.1.pdf)).
4. **A slip-on drill guide cannot be a close fit on all tubes.** Standard 1x2 tube may vary by 0.018-0.025 in at the corners and by 0.025-0.035 in at mid-face ([Aluminum Association Tables 12.2-12.5](https://www.aluminum.org/sites/default/files/2022-12/Tables_12.2-12.5.pdf)). The guide must press against one datum face and one end stop, and be clamped there.
5. **Never load a printed part across its layers without a derating factor.** Strength across layers ranges from 26 % (ASA) to 90 % (PLA) of the in-plane value, depending on the filament and on how the maker tested it.
6. **Shop accuracy sets the design.** Plan on about 1/16 in for a cut to a line, 1/32 in with a stop, and 0.010 in for a bushed hole. The last two are *estimates* until the team measures its own coupons. Use slots, shims and adjustable tensioners where a design needs better.
7. **Three bushing pocket sizes cover the FRC hole set.** 5/16 in OD for #30 and #21, 3/8 in OD for #9 and #7, 1/2 in OD for F.

## 1. Fasteners

### 1.1 Threads and holes, inch

Major diameter and stress area are from the [Unbrako Engineering Guide](https://unbrako.com/images/downloads/engguide.pdf). Tap drill (about 75 % thread, for aluminium) and shop clearance drills are from the [University of Florida chart](https://web.mae.ufl.edu/designlab/Lab%20Assignments/EML2322L%20Tap%20Drill%20Chart.pdf). Pitch diameter is *calculated* as `major - 0.64951905/TPI`.

| Thread | Major in | Pitch dia in | Stress area in2 | Tap drill | Close hole | Free hole | ASME B18.3 close / normal |
|---|---|---|---|---|---|---|---|
| 4-40 | .112 | .0958 | .00604 | #43 (.089) | #32 (.116) | #30 (.1285) | .125 / .136 |
| 6-32 | .138 | .1177 | .00909 | #36 (.1065) | #27 (.144) | #25 (.1495) | .154 / .1695 |
| 8-32 | .164 | .1437 | .0140 | #29 (.136) | #18 (.1695) | #16 (.177) | .180 / .1935 |
| 10-32 | .190 | .1697 | .0200 | #21 (.159) | #9 (.196) | #7 (.201) | .2055 / .221 |
| 1/4-20 | .250 | .2175 | .0318 | #7 (.201) | F (.257) | H (.266) | .2656 / .2812 |
| 1/4-28 | .250 | .2268 | .0364 | #3 (.213) | F (.257) | H (.266) | .2656 / .2812 |
| 5/16-18 | .3125 | .2764 | .0524 | F (.257) | P (.323) | Q (.332) | .3281 / .3437 |
| 3/8-16 | .375 | .3344 | .0775 | 5/16 (.3125) | W (.386) | X (.397) | .3906 / .4062 |

Tap makers advise a smaller thread percentage in deep holes: 60-70 % for deep holes in aluminium and 75-85 % in thin sheet, with `drill = major - 0.01299 x percent / TPI` ([OSG chart](https://res.cloudinary.com/osg-usa-inc/image/upload/v1717093846/Literature/03%20-%20Charts%20and%20Guides/OSG_-_Chart_-_Tap_Drill_Size_and_Pitch_Diameter_Limit_-_Vol_3_-_2024_-_IA.pdf)). For 10-32, 75 % is 0.1596 in and 65 % is 0.1636 in.

### 1.2 Threads and holes, metric

Stress areas from [Unbrako](https://unbrako.com/images/downloads/engguide.pdf), tap drills from the [Florida chart](https://web.mae.ufl.edu/designlab/Lab%20Assignments/EML2322L%20Tap%20Drill%20Chart.pdf), clearances (ISO 273) from [Albany County Fasteners](https://www.albanycountyfasteners.com/media/6b/b8/g0/1764944339/clearance-hole-chart.pdf).

| Thread | Pitch dia mm (calc.) | Stress area mm2 | Tap drill mm | Close / normal / loose mm |
|---|---|---|---|---|
| M2x0.4 | 1.740 | 2.07 | 1.60 | 2.2 / 2.4 / 2.6 |
| M2.5x0.45 | 2.208 | 3.39 | 2.05 | 2.7 / 2.9 / 3.1 |
| M3x0.5 | 2.675 | 5.03 | 2.50 | 3.2 / 3.4 / 3.6 |
| M4x0.7 | 3.545 | 8.78 | 3.30 | 4.3 / 4.5 / 4.8 |
| M5x0.8 | 4.480 | 14.2 | 4.20 | 5.3 / 5.5 / 5.8 |
| M6x1.0 | 5.350 | 20.1 | 5.00 | 6.4 / 6.6 / 7.0 |
| M8x1.25 | 7.188 | 36.6 | 6.80 | 8.4 / 9.0 / 10.0 |

### 1.3 Screw heads, 10-32 and 1/4-20

All sizes, including metric, flat and shoulder screws, are in the YAML with stocked lengths from the [Unbrako US Product Guide](https://unbrako.com/images/downloads/Unbrako_US_Product_Guide.pdf).

| Screw | Head dia max in | Head height max in | Hex key |
|---|---|---|---|
| 10-32 socket head | .312 | .190 | 5/32 |
| 10-32 button head | .361 | .101 | 1/8 |
| 10-32 flat head, 82 deg | .411 (theoretical sharp) | .127 | 1/8 |
| 1/4-20 socket head | .375 | .250 | 3/16 |
| 1/4-20 button head | .437 | .132 | 5/32 |
| 1/4 shoulder screw (10-24 thread) | .375 | .188 | 1/8 |

- Common 10-32 socket head lengths run 1/4, 5/16, 3/8, 1/2, 5/8, 3/4, 7/8, 1, 1-1/4, 1-1/2, 1-3/4, 2, 2-1/4, 2-1/2 and 3 in ([Unbrako US guide, p. 26](https://unbrako.com/images/downloads/Unbrako_US_Product_Guide.pdf)). The same maker lists 10-32 button heads only to 1 in.
- A flat head 10-32 is 0.127 in tall, so it is deeper than a 1/8 in plate and cannot be flush in it.
- A standard 1/4 in shoulder screw has a **10-24** thread ([Unbrako](https://unbrako.com/images/downloads/engguide.pdf)). WestCoast Products sells 1/4 in shoulder screws with 10-32 threads in 3/8, 21/32, 23/32 and 7/8 in lengths ([WCP fasteners](https://docs.wcproducts.com/welcome/frc-build-system/hardware-and-tools/fasteners)). The BOM must name which one.
- 1/4, 5/16 and 3/8 hex cap screws need 7/16, 1/2 and 9/16 in wrenches, with head heights of .163, .211 and .243 in maximum ([ASME B18.2.1 table](https://cdn2.shopify.com/s/files/1/0056/7856/3437/files/CapScrewgr5-8.pdf)).

### 1.4 Nuts and washers

| Thread | Nut across flats in | Plain nut height max in | Nylon locknut height max in | SAE washer OD / nominal thickness in |
|---|---|---|---|---|
| 4-40 | .250 | .098 | .153 | .312 / .032 |
| 6-32 | .312 | .114 | .188 | .375 / .049 |
| 8-32 | .344 | .130 | .239 | .438 / .049 |
| 10-32 | .375 | .130 | .249 | .500 / .049 |
| 1/4 | .438 | .226 | .328 | .625 / .065 |
| 5/16 | .500 | .273 | .359 | .688 / .065 |
| 3/8 | .562 | .337 | .468 | .812 / .065 |

Sources: [machine screw nuts](https://cdn.sparkfun.com/assets/2/c/6/7/e/4-40_hex_nut_datasheet.pdf), [finished hex nuts](https://cdn2.shopify.com/s/files/1/0056/7856/3437/files/Nutsfingr2galvss.pdf), [Albany locknuts](https://www.albanycountyfasteners.com/media/12/71/f4/1754864043/us-nylon-inserted-hex-lock-nut-size-chart.pdf), [Fastenal locknuts](https://www.jmesales.com/content/docs/Fastenal/NYLK.NE.N2.Z.05.pdf), [SAE washers](https://www.brightonbest.com/download/pds/SAE%20Flat%20Washers.pdf). Metric nuts, DIN 985 locknuts and DIN 125 washers are in the YAML.

SAE #6-#10 washers may be anywhere from 0.036 to 0.065 in thick ([Brighton-Best](https://www.brightonbest.com/download/pds/SAE%20Flat%20Washers.pdf)). They are not precision shims.

### 1.5 Torque, engagement and pull-out

- **Maker torque, plain finish, screw strength only** ([Unbrako](https://unbrako.com/images/downloads/engguide.pdf)): 10-32 alloy socket head 91 in-lb, 10-32 alloy button or flat head 45 in-lb, 10-32 stainless socket head 45 in-lb, 1/4-20 alloy socket head 200 in-lb. These values assume the mating thread is strong enough. It is not in thin aluminium.
- **Pull-out** ([NASA RP-1228, p. 21](https://ntrs.nasa.gov/api/citations/19900009424/downloads/19900009424.pdf)): `P = pi x d_m x F_s x L / 3`, where `d_m` is about the pitch diameter and `F_s` is the shear strength of the threaded material. The factor 1/3 is empirical. *Limits:* static load, full threads, a separate check for metal near an edge.
- **Example** (*calculated*): 10-32 in 0.125 in of 6061-T6, `F_s` = 0.6 x 38,000 = 22,800 psi. `P = pi x 0.1697 x 22,800 x 0.125 / 3 = 506 lb`. In 6063-T5 it is 293 lb. In a shaft end tapped 3/8 in deep it is 1519 lb.
- **Torque that thread allows** (*calculated*, `T = K F d`, K = 0.2, safety factor 2): `0.2 x 253 x 0.190 = 9.6 in-lb` in a 1/8 in wall. The nut factor of about 0.2 comes from a [bolted joint reference](https://wikipedia.com/wiki/Shear_joint) and [DuPont](https://www.dupont.com/knowledge/know-your-fastener-k-factor.html) gives a range of 0.1-0.25 (both read through search results only).
- A community guideline is about five threads of engagement. 10-32 in a 1/8 in wall gives four, which "holds up fine" for light jobs such as bearing retention ([FRCDesign](https://www.frcdesign.org/design-handbook/structure/fasteners/)).
- **Edge distance and spacing** ([NASA RP-1228, p. 21](https://ntrs.nasa.gov/api/citations/19900009424/downloads/19900009424.pdf)): nominal 2D and minimum 1.5D from hole centre to edge, and 4D between fasteners. For a #10 screw, 2D is 0.38 in and 4D is 0.76 in. Holes on the common 1/2 in grid are therefore closer than 4D, so adjacent holes should not all be counted at full strength.

### 1.6 Rivets

Strengths are ultimate, for one rivet, from [Marson](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/5880/a3862.pdf). The [POP catalogue](https://res.cloudinary.com/syndigo-sbd-ps/image/upload/q_auto/Stanley%20Engineered%20Fastening%20%28SEF%29/Public/sef-resources/library/user-manuals-and-documentation/POP-Rivet-Catalog.pdf) agrees within about 15 %.

| Rivet | Hole in | All aluminium shear / tension lb | Aluminium body, steel mandrel lb | Steel lb |
|---|---|---|---|---|
| 1/8 | #30, .129-.133 | 155 / 240 | 225 / 315 | 305 / 410 |
| 5/32 | #20, .160-.164 | 230 / 340 | 300 / 470 | 420 / 600 |
| 3/16 | #11, .192-.196 | 330 / 515 | 465 / 700 | 610 / 870 |

- Grip range is part of the part number. A 1/16 in tube wall plus a 1/8 in gusset is a 0.1875 in grip, which fits AB6-4 (.126-.250). The full grip table is in the YAML.
- WCP stocks 5/32 rivets for .030-.250 in and 3/16 rivets for .090-.500 in grips ([WCP](https://docs.wcproducts.com/welcome/frc-build-system/hardware-and-tools/fasteners)). Body material and strength are not stated.

### 1.7 Rivet nuts, heat-set inserts and retaining rings

- **Rivet nuts** ([McMaster 10-32](https://www.mcmaster.com/products/rivet-nuts/thread-size~10-32/), [1/4-20](https://www.mcmaster.com/products/rivet-nuts/thread-size~1-4-20/)): 10-32 ribbed aluminium, 19/64 in hole, grip .020-.130 (94020A335) or .130-.225 (94020A339). 1/4-20 ribbed, 25/64 in hole, grip .027-.165 (94020A343). A 1/8 in wall is right at the edge of the first 10-32 grip range, so measure the wall.
- **Heat-set inserts** ([SPIROL design guide](https://uk.spirol.com/assets/files/ins-threaded-inserts-design-guide-uk.pdf)): straight hole for 10-32/M5 .252 in (+.003), 4-40/M3 .157 in, 1/4-20/M6 .315 in. Hole depth is insert length plus two pitches. Boss diameter is 2-3 times insert diameter. The hole in the mating part must be smaller than the insert so the insert cannot be pulled through.
- **Retaining rings** ([Rotor Clip SH table](https://www.rotorclip.com/wp-content/uploads/2023/06/sh.pdf)): 1/2 in shaft uses SH-50, groove .468 +/-.002 dia x .039 (+.003/-0) wide, ring .035 thick, clearance diameter .77 in while fitting. The groove is rated 550 lb (safety factor 2) on a cold rolled steel shaft. Cut in 1/2 in hex bar the groove is .016 in deep at the flats and .055 in deep at the corners (*calculated*).
- **Shaft end screw instead of a ring.** REV sells 1/2 in rounded hex with 10-32 tapped ends, and says the 36 in stock may need a #21 (.159) drill before tapping ([REV docs](https://docs.revrobotics.com/ion-build-system/motion/shafts-spacers-collars)). This suits the team lathe. The tap drill hole removes under 1 % of the shaft's torsional stiffness (*calculated*).

## 2. Materials

"Min" is a specified minimum and is safe to design with. "Typ" is a typical value and is not.

| Material | Density | Modulus | Yield | Ultimate | Kind | Source |
|---|---|---|---|---|---|---|
| 6061-T6 tube | about 2.70 g/cm3 (est.) | 10.0 Msi | 35 ksi | 38 ksi | min | [AA 12.1](https://www.aluminum.org/sites/default/files/2022-12/Table_12.1.pdf), modulus [ETB](https://www.engineeringtoolbox.com/properties-aluminum-pipe-d_1340.html) |
| 6063-T5 / T52 tube | not found | 10.0 Msi | 16 ksi | 22 ksi | min | same |
| 7075-T6 tube under 1/4 in wall | not found | 10.4 Msi | 70 ksi | 78 ksi | min | same |
| 5052-H32 sheet | 2.68 g/cm3 | 10.2 Msi | 28 ksi | 33 ksi | typ | [Elgin](https://www.mwcomponents.com/uploads/Resource-Center/Elgin-Material-Sheets/Aluminum-5052-H32-Fact-Sheet_Elgin.pdf) |
| 4130 normalized tube | not found | not found | 75 ksi | 95 ksi | min | [Plymouth Tube](https://www.plymouth.com/wp-content/uploads/2026/03/ProMoly_Bifold_2017.pdf) |
| Polycarbonate sheet | 1.20 g/cm3 | 2340 MPa | 62 MPa | 66 MPa | typ | [TUFFAK GP](https://plaskolite.com/docs/default-source/pds/pds329_tuf_gp_metric.pdf) |
| Delrin 150 | 1.42 g/cm3 | 450 ksi | 11.1 ksi | - | typ | [Delrin 150](https://www.plasticsintl.com/media/05oith4t/delrin-150-data-sheet.pdf) |

### 2.1 Printed plastics

All are maker values from test bars, normally 100 % infill. XY is in the layer plane, Z is across layers.

| Filament | Density g/cm3 | XY MPa | Z MPa | Z/XY | XY modulus MPa | Heat deflection C at 1.8 / 0.45 MPa | Source |
|---|---|---|---|---|---|---|---|
| PLA Basic | 1.24 | 39 | 35 | .90 | 2680 | 54 / 57 | [Bambu](https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_PLA_Basic_Technical_Data_Sheet.pdf) |
| PLA-CF | 1.22 | 38 | 26 | .68 | - | 54 / 55 | [Bambu](https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_PLA-CF_Technical_Data_Sheet_V3.pdf) |
| PETG | 1.27 | 47 | 18 | .38 | 1500 | 68 / 68 | [Prusament](https://storage.googleapis.com/prusa3d-content-prod-14e8-wordpress-prusament-prod/2023/10/9f8d2165-tds_prusament-petg_n_en.pdf) |
| ASA | 1.07 | 42 | 11 | .26 | 1600 | 86 / 93 | [Prusament](https://storage.googleapis.com/prusa3d-content-prod-14e8-wordpress-prusament-prod/2024/05/bc8551ef-tds_prusament-asa_2024_en.pdf) |
| ABS | 1.05 | 41 | 32 | .78 | 3800 (1880 bending) | 84 / 87 | [Bambu](https://www.additive-x.com/shop/mpattachments/file/viewonline/id/566/product_id/2315) |
| PC Blend | 1.22 | 63 | 21 | .33 | 1900 | 93 / 113 | [Prusament](https://prusament.com/wp-content/uploads/2022/10/PCBlend_Prusament_TDS_2022_16_EN.pdf) |
| PolyMax PC | 1.19 | 53 | 41 | .78 | 2435 | 99 / 114 | [Polymaker](https://polymaker.com/wp-content/uploads/TDS_Polymaker_PolyMax-PC_V5.5_2026-01-05_EN.pdf) |
| PAHT-CF, dry | 1.06 | 92 | 47 | .51 | 3860 | 170 / 194 | [Bambu](https://uwaterloo.ca/rapid-prototyping-centre/sites/default/files/uploads/documents/bambu_paht-cf_technical_data_sheet_v2.pdf) |
| TPU 95A | 1.20 | 29.6 | 23.2 | .78 | 9.2 | - | [Bambu](https://cdn.shopify.com/s/files/1/0645/5876/0155/files/Bambu_TPU_95A_Technical_Data_Sheet.pdf) |

- The low ratios are Prusa's "interlayer adhesion" and the high ones are Bambu and Polymaker's upright tensile bars. The methods differ, so the ratio is not a fair ranking of the brands. Bambu also annealed its PLA bars.
- **Design rule for the framework** (*estimated*): default Z allowable = 0.25 x datasheet XY strength for all filaments, unless a team coupon says otherwise. This is the lowest ratio found.
- **Creep.** Plastics keep stretching under steady load, and can fail below yield. Creep strength is usually missing from filament datasheets ([Open Engineering 2024](https://doaj.org/article/4f7830e899324d5eb9c03dd0022f4e3a), abstract through a search result). No allowable long-term stress was found. Do not hold bolt preload, belt tension or spring load through printed plastic alone: put a metal sleeve or washer in the load path.
- **Heat.** PLA softens at 54-57 C under load. Do not use PLA against a motor face or in a robot left in a hot vehicle.

## 3. Shop practice

### 3.1 Accuracy to plan for

| Process | Plan on (plus or minus) | Status |
|---|---|---|
| Drill press, hole size | .005 in (usual band .002-.010) | [Florida tolerance chart](https://web.mae.ufl.edu/designlab/Lab%20Assignments/EML2322L-Tolerances.pdf) |
| Manual lathe | .005 in (usual band .002-.010) | same |
| File or disc sander to a line | .010-.020 in | same |
| Chop saw to a pencil line | 1/16 in | [machinist forum](https://hobby-machinist.com/threads/cutting-aluminum-square-tubing-asking-for-suggestions.113432/page-2) |
| Chop saw with clamped stop | 1/32 in | estimated |
| Band saw or hacksaw to a line | 1/16 in | estimated |
| Centre punch and hand drill, hole position | 1/32 in | estimated |
| Bushed guide clamped to a datum, hole position | .010 in | estimated |

No source measured high school tools. A freehand hacksaw cut will not be square; the usual fix is to rough cut and finish on a sander (same forum). Calipers also have error, about .001 in per inch measured ([Florida](https://web.mae.ufl.edu/designlab/Lab%20Assignments/EML2322L-Tolerances.pdf)), so long parts should be measured from one end.

### 3.2 Tube, crush blocks and shafts

- Drill from both sides using a guide. Drilling through both walls from one side adds the drill's lean to the far hole (*engineering reasoning*: 1 degree of lean over 2 in is .035 in).
- A bolt through a tube can crush it. The community answer is a printed **crush block** inside the tube ([FRCDesign](https://frcdesign.org/design-handbook/structure/design-for-3d-printing/)). Because of creep, a metal sleeve is better for a joint that must stay tight. The block must clear an inside width that varies with wall and width tolerance.
- **Tapped hex end:** face the end on the lathe, centre drill, drill #21 for 10-32, tap. Use engagement of at least 2D (.38 in), which gives 1519 lb pull-out in 6061-T6 (*calculated*, section 1.5).
- **Step drills** cut round holes in thin sheet, but each step is short. The step must be taller than the wall is thick (*engineering reasoning*). No source with accuracy data was opened.

### 3.3 Polycarbonate

From the [Interstate Plastics fabrication guide](https://www.interstateplastics.com/docs/polycarbonate-fabrication-guide-r2.pdf): drill point 60-90 deg; 1750 rpm at 1/8 in, 1000-1500 rpm at 1/4 in, 350-500 rpm at 1/2 in; keep hole centres at least 2 hole diameters from an edge; oversize holes for expansion; no petroleum cutting oil; line bend at 155-165 C; cold curve radius at least 100 times thickness. A 24 in sheet grows about .033 in over 20 C (*calculated* from 68 um/m.K). Most threadlockers craze polycarbonate ([FRCDesign](https://www.frcdesign.org/design-handbook/structure/fasteners/)). Sheet sold as 1/4 in is sometimes 6 mm ([FRCDesign materials](https://www.frcdesign.org/design-handbook/structure/materials/)).

### 3.4 Safety points for student job cards

- Safety glasses always. No gloves, jewellery or loose sleeves at a drill press ([CMU](https://www.cmu.edu/ehs/Workplace-Construction/documents/ehs---drill-press-safety.pdf), [University of Washington](https://phys.washington.edu/sites/phys/files/documents/shops/drill_press.pdf)).
- Never hold the work by hand. Clamp it or use a vise or dedicated jig ([Washington](https://phys.washington.edu/sites/phys/files/documents/shops/drill_press.pdf)).
- Remove the chuck key. Ease pressure at breakthrough. Clear chips with a brush, not fingers ([CMU](https://www.cmu.edu/ehs/Workplace-Construction/documents/ehs---drill-press-safety.pdf)).
- Hearing protection at the chop saw. No gloves at powered tools ([Everybot docs](https://robonauts-everybot.github.io/Everybot-Docs/fundamentals/tools-and-machinery/cutting-materials)).
- A drill guide does not replace a clamp. Put this on every generated job card.

## 4. Drill guides and jigs

### 4.1 Bushings that can be bought

Bore tolerance is +.0001/+.0004 in. Body tolerance is +.0013/+.0016 in over nominal for 1/4 to 3/8 in OD and +.0014/+.0017 for 1/2 in OD ([McMaster](https://www.mcmaster.com/bearings/id~0-201/)). They are ANSI type P (headless) or H (headed).

| Drill | Bore in | Best OD | 1/2 in long part | Other lengths |
|---|---|---|---|---|
| #30 (1/8 rivet) | .1285 | 5/16 | 8491A032 | 1/4 OD, 1/4-1 in, see YAML |
| #21 (10-32 tap) | .159 | 5/16 | 8491A104 | 3/8, 3/4 |
| #9 (10-32, 3/16 rivet) | .196 | 3/8 | 96511A661 | 1/4, 3/8, 3/4, 1 |
| #7 (10-32 free, 1/4-20 tap) | .201 | 3/8 | 8491A161 | 1/4, 3/8, 3/4, 1 |
| F (1/4 clearance) | .257 | 1/2 | 8491A273, headed 8492A175 | 3/4 |

Prices could not be read automatically.

### 4.2 Guide design values

| Feature | Value | Basis |
|---|---|---|
| Bushing length | about 2 x hole diameter; 1/2 in suits #9 and F | [Carr Lane](https://www.carrlane.com/engineering-resources/technical-information/manual-workholding/drill-bushings/installation-and-technical-data) |
| Chip gap under bushing | 1 x drill diameter for aluminium (5 mm for #9) | same. A second [Carr Lane page](https://www.carrlane.com/engineering-resources/technical-information/design-standards-engineering-information/understanding-standard-drill-bushing-types) allows 1/2 to 1-1/2 |
| Interference in steel plate | .0005-.0008 in headless, .0003-.0005 in headed | second Carr Lane page |
| Interference in printed plastic | **no source.** Test bores at body size minus 0, .05, .10, .15 and .20 mm | to be measured |
| Hole for steel plate | 3/8 OD: ream .3757-.3760 | first Carr Lane page |

A useful estimate of the angle error (*calculated*): `error = c x (1/2 + S/L)`, with `c` the drill clearance, `S` the chip gap and `L` the bushing length. For c = .0014, S = .19, L = .50 the error is .0012 in. Bushing slop is therefore tiny. **Guide placement and clamping set the accuracy, not the bushing.** So a longer bushing is not worth a tall guide.

Recommended printed guide (*design proposal*, built on the facts above):

1. Three-sided channel over the tube, with one fixed pad face (datum edge) and one end stop (datum end). The opposite side has a screw or wedge that pushes the tube onto the pads.
2. Clear opening of 1.045 in and 2.035 in for a 1x2 tube: largest mid-face size (1.035, 2.025) plus .010 in. The smallest tube (.982 in) then has .063 in of slack, which is why the clamp is required.
3. Relieve the inside corners by at least 1/16 in. The tube's outside corner radius may be anything up to 1/32 in when not specified ([AA Table 12.x](https://www.aluminum.org/sites/default/files/2022-12/Tables_12.10-12.14.pdf)).
4. Print with the bushing axis vertical, so layers do not take the drill thrust as peel. Vertical holes print undersize, so make the bushing bore a drilled or reamed hole after printing if it must be accurate ([Hubs](https://www.hubs.com/knowledge-base/how-design-parts-fdm-3d-printing/)).
5. Prefer headed bushings loaded from the top, so drilling thrust pushes the head onto the print. Headed parts were only confirmed for the F size; check stock for #9.
6. At the 1/2 in hole pitch, 3/8 in OD bushings leave a .125 in web between bores. 1/2 in OD bushings would touch, so F holes need a 3/4 in pitch or an indexing pin.
7. Emboss the part ID, drill size, datum arrow and revision on the guide.
8. Index long patterns with a pin through the last drilled hole. Report the error stack: each step adds its own error.

A 3D printed clip-on guide with a steel press-fit bushing is already sold by AndyMark for its peanut extrusion ([RobotShop listing](https://ca.robotshop.com/products/andymark-3d-printed-peanut-extrusion-drill-guide-w-steel-press-fit-bushing)).

### 4.3 Printed clearances

[University of Florida makerspace](https://makerspace.uflib.ufl.edu/services/3dprocess/recommended-software-for-3d-printing/designing-for-3d-printing-tolerances-on-the-mk4-and-xl/), for Prusa MK4 and XL: .15-.20 mm tight, .20-.25 mm standard sliding, .30-.40 mm loose. The loose end also suits print-in-place parts. Prusa says to expect about .2 mm accuracy and to leave .3 mm or more for moving parts ([Prusa](https://help.prusa3d.com/article/modeling-with-3d-printing-in-mind_164135)). Neither page says if clearance is per side or total.

### 4.4 Tube tolerances

For 1x2 in 6061 or 6063 tube, [AA Tables 12.2-12.5](https://www.aluminum.org/sites/default/files/2022-12/Tables_12.2-12.5.pdf) and [12.10-12.14](https://www.aluminum.org/sites/default/files/2022-12/Tables_12.10-12.14.pdf), May 2009, based on ANSI H35.2:

- At corners: 1 in side +/-.018, 2 in side +/-.025. Away from corners: 1 in side +/-.035, 2 in side +/-.025.
- Wall .062-.124: mean +/-.007, any point +/-.010. Wall .125-.249: mean +/-.008, any point +/-.015.
- Angularity +/-2 deg. Factory cut end square to 1 deg. A 1 deg end over a 2 in face is .035 in.

### 4.5 Paper drilling templates

Print at 100 % or "Actual size" with every "Fit" option off, then measure the longest reference on the sheet with a steel rule. `scale = measured / intended` ([Docuslice guide](https://docuslice.com/blog/2026-08-05-How-to-Print-a-Life-Size-Template-at-1-to-1-Scale/)). A long reference shows errors a short one hides. Generated PDFs should carry an **X and a Y bar** of at least 6 in, a box for the measured value and the accept limit. A limit of .015 in over 6 in (.25 %) is a proposal. Paper is for centre punching only, not for accuracy better than the punch.

## 5. Formulas, limits and worked examples

All results were computed by script and are meant to become unit tests (use a relative tolerance of 0.1 %).

**5.1 DC motor with a current limit.** Constants from [WPILib DCMotor v2025.3.2](https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2025.3.2/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java).
`R = V/Istall`, `Kt = Tstall/Istall`, `Kv = w_free/(V - R I_free)`, `I = min(I_limit, (V - w/Kv)/R)`, `T = Kt I`.
*NEO:* 12 V, 2.6 N.m, 105 A, 1.8 A, 5676 rpm gives R = .114286 ohm, Kt = .0247619 N.m/A, Kv = 50.3964 rad/s/V. At a 40 A limit torque is .990476 N.m, and it stays flat up to 3575 rpm, where power is 370.8 W. *Vortex* (3.60 N.m, 211 A, 3.6 A, 6784 rpm) at 40 A: .682464 N.m up to 5593 rpm. *NEO 550* (.97, 100, 1.4, 11000) at 40 A: .388 N.m up to 6694 rpm.
*Limits:* steady state, no heating, no battery sag. At the same current the Vortex makes less torque than a NEO; it wins on speed.

**5.2 Hex section.** With F the distance across flats: `A = .866025 F^2`, `I = (5 sqrt(3)/144) F^4`, bending modulus `I/(F/sqrt(3))` at a corner. *F = .5 in:* A = .216506 in2, I = .00375879 in4, S = .0130208 in3.
Torsion (no closed form): the exact values are `J = .11505 F^4`, `tau_max = T/(.1877 F^3)`, found by two independent numerical methods. Handbooks print .1154 and .189, which is within 0.7 percent. The coefficient .189 is also quoted in a [search result for Engineering Toolbox](https://www.engineeringtoolbox.com/torsion-shafts-d_947.html).

**5.3 Tube section.** `I = (b h^3 - b_i h_i^3)/12`, sharp corners. Thin-wall torsion `J = 4 A_m^2 t / perimeter`.

| Tube | I strong in4 | I weak in4 | J in4 | lb/ft at .0975 lb/in3 |
|---|---|---|---|---|
| 1x2x1/16 | .186015 | .0619914 | .143449 | .420 |
| 1x2x1/8 | .331706 | .105143 | .244695 | .804 |

**5.4 Beams.** Simply supported, centre load: `d = P L^3/(48 E I)`, `M = P L/4`. Cantilever, end load: `d = P L^3/(3 E I)`, `M = P L` ([Missouri S&T beam table](https://web.mst.edu/jthomas/classes/2210/formulas/mst_beam_table.pdf)).
*1x2x1/16, strong way, 24 in, 100 lb at centre, E = 10 Msi:* d = .0154826 in, stress 3226 psi. *Same tube, 24 in cantilever, 25 lb:* d = .0619306 in, stress 3226 psi.
*Limits:* small deflection, elastic, no wall crushing at the load, no joint slip. A riveted frame will be softer than this.

**5.5 Combined bending and torsion.** `s' = sqrt(s^2 + 3 t^2)` (von Mises; [Iowa State shaft notes](https://www.engineering.iastate.edu/~gkstarns/me325/shafts_4.pdf) use the same method). *1/2 in hex, M = 125 lb-in, T = 150 lb-in:* s = 9600 psi, t = 6349 psi, s' = 14,598 psi, safety factor 2.40 on 35 ksi. Twist over 10 in with G = 3.8 Msi is 3.14 deg.
*Limits:* static only. Bending peaks at the corners and torsion at mid-flat, so adding them is conservative. Grooves, set screws and reversing loads need a fatigue check.

**5.6 Bearing life.** `L10 = (C/P)^3` million revolutions for ball bearings ([NSK](https://www.nsk.com/am-en/tools-resources/knowledge-center/bearing-abcs/dynamic-load-ratings-and-fatigue-life/)), `hours = L10 x 10^6/(60 n)`. *C = 1000, P = 120 (same unit), 600 rpm:* 578.7 million rev, 16,075 h. *Limits:* 90 % reliability, clean, aligned, no shock. Treat the result as a check, not a promise, on a robot that takes impacts.

**5.7 Belt centre distance.** `Y = L - pi/2 (d1 + d2)`, `C = (Y + sqrt(Y^2 - 2 (d2 - d1)^2))/4` (approximate); exact: solve `L = 2 C sin(th/2) + th d1/2 + (2 pi - th) d2/2` with `th = 2 acos((d2 - d1)/(2C))` ([Gates](https://gates.com/content/dam/documents-library/whitepapers/timing-belt-theory-white-paper.pdf)). *5 mm pitch, 24T and 48T, 90T belt:* C = 133.635 mm approximate, 133.633 mm exact, wrap 163.57 deg, 10.9 teeth in mesh. *Two 24T pulleys:* C = 165 mm exactly.

**5.8 Chain length.** `L = 2C + (N + n)/2 + ((N - n)/2 pi)^2/C` in pitches ([Autodesk](https://help.autodesk.com/cloudhelp/2025/ENU/Inventor-Help/files/GUID-A462C258-197E-43D3-A25C-0C97A7DA6039.htm)). Round up to an even number and solve back for C. *#25 chain, 16T and 48T, 10 in:* 112.65, use 114 pitches, C = 10.170 in. *Limit:* ignores chain stretch, so leave tensioner travel.

**5.9 Gear tooth stress (Lewis).** `s = Kv W P/(F Y)`, `W = 2T/d`, `V = .262 d rpm` ft/min. Martin uses `Kv = (600 + V)/600` ([Martin](https://www.martinsprocket.com/docs//catalogs/engineering/engineering%20catalog/gear-engineering-data.pdf)). Shigley uses `(1200 + V)/1200` for cut teeth ([ch. 14](https://highered.mheducation.com/sites/dl/free/9814595284/1054140/Budynas_Chapter_14.pdf)). *20 DP, 14T, .5 in face, 20 deg, 40 lb-in at 1500 rpm:* V = 274.9 ft/min, W = 114.3 lb, s = 24,152 psi (Martin, Y = .276) or 20,284 psi (Shigley, Y = .277). *Limits:* one tooth carries all the load, no wear check, no shock factor.

**5.10 Flywheel.** `E = J w^2/2`, `t = J w/T` while current limited, with `T = Kt (I - I0)`: the 1.8 A free current is subtracted before torque is worked out. After a shot `w2 = sqrt(w^2 - 2E/J)`. *J = .004 kg.m2, one NEO, 1:1, 40 A, 4000 rpm:* E = 350.9 J and spin-up 1.79 s. One .215 kg ball at 15 m/s takes 24.19 J, so speed drops to 3860 rpm (3.5 %) and recovers in .075 s. *Limits:* ignores slip, ball spin and air drag. Measure the real drop and correct the model.

**5.11 Elevator.** `F = n Kt I G eta/r`, `a = F/m - g`, `v_free = w_free r/G`, trapezoid time `d/v + v/a`. *8 kg, 1.5 in pitch diameter drum (r = 19.05 mm), 2 NEO, 6:1, 85 %, 40 A:* F = 530 N, free speed 1.887 m/s, holding current 5.03 A each with no friction, 1 m at 1.5 m/s and 5 m/s2 takes .967 s and needs 8.93 A each while speeding up. At 1.5 m/s the motor turns 4511 rpm and can still draw 23.0 A. *Limits:* one stage. A cascade stage doubles speed and halves force at the carriage. Add spring force, bearing drag and rope stretch.

**5.12 Arm.** `T = m g L cos(angle)`, motor current `T/(G eta Kt)`. *4 kg at .5 m, one NEO, 100:1, 80 %:* 19.61 N.m level, 9.90 A to hold, 79.2 N.m at 40 A, ratio 4.04. *Limits:* point mass, no backlash, no hard-stop impact. Check hard-stop impact separately, because it can exceed the holding torque.

**5.13 Springs.** `k = G d^4/(8 D^3 Na)` with D the mean coil diameter ([AJ Design](https://ajdesigner.com/suspension-spring/); music wire G about 11.5 Msi). Stress `t = Kw 8 F D/(pi d^3)`, `Kw = (4C - 1)/(4C - 4) + .615/C`. *d = .0625, D = .5, 20 coils:* k = 8.774 lb/in. At 2 in stretch F = 17.55 lb and t = 108,354 psi. *Limits:* extension springs also have initial tension and hook stress. Use the maker's load limit.

**5.14 Drum capacity.** `L(ft) = (A + D) A B .2618/d^2`, A = (flange - barrel)/2, inches. The form is in the [Certex](https://www.certex.com/calculating-drum-capacity/) drum guide (search result) and was re-derived here by adding up the layers. *1.0 barrel, 2.0 flange, 1.5 wide, 1/8 rope:* 18.85 ft full, 15.08 ft at the 80 % working limit advised by [Ingersoll Rand](https://liftingsolutions.ingersollrand.com/en/winch-selection-support/drum-capacity-definitions) (search result). A single layer holds 3.53 ft. *Limit:* effective radius changes with each layer, so use one layer when position matters.

**5.15 Tipping.** Static limit `a/g = b/h`, b the distance from the centre of mass to the tipping wheel line and h its height. *b = .30 m, h = .35 m:* .857 g and 40.6 deg. *h = .70 m, mechanism up:* .429 g and 23.2 deg. *Limits:* rigid body, no wheel lift bounce, no contact with other robots. Wheel grip also caps acceleration, so tipping only governs when `b/h` is below the grip coefficient. Derived from moments about the wheel line.

## Implications for the framework

1. Store holes as (purpose, nominal, allowed range, drill, guide bushing). Validate every hole against the purpose. A 3/16 rivet in a .201 hole should raise a warning.
2. Make tube alloy, temper and measured wall required on every tube instance. Default margins to 16 ksi yield when unknown.
3. Add a thread check: engagement, wall and alloy give a pull-out load and a maximum torque. Reject structural loads on 10-32 threads in 1/16 in wall.
4. Generate fastener stacks automatically: grip + washers + nut height + two threads, then pick the next stocked length from the YAML. Warn for button heads over 1 in.
5. Rivet choice needs grip. Compute it from the actual stack, not from a default.
6. Keep three bushing pockets (5/16, 3/8, 1/2 OD) and one bushing length (1/2 in). Put printed bore offset in the printer profile, not in the model.
7. Dimension generated guides from the datum edge and the datum end. Never from the tube centreline.
8. Give every printed part a stated load direction, and derate across layers.
9. Attach a tolerance to each process and run a stack-up for parts like gearbox plates and bearing holes. Bearing bores need better than drilled accuracy, so buy the block or print the housing.
10. Every formula should return its limits next to its result, and mark the inputs that are estimates.
11. Each job card needs the safety line, the drill size, the datum picture and a first-part check.
12. Add a "coupon" generator early: bushing bore ladder, clearance ladder, Z-pull bar, insert hole test. It replaces most of the estimates in this report.

## Conflicts between sources

| Topic | Values | Trust |
|---|---|---|
| 10-32 clearance | .196/.201 (FRC and shop charts) or .2055/.221 (ASME B18.3 as printed by Unbrako) | .196/.201. FRC parts are drilled to it |
| Metric clearance, M3 | 3.2/3.4 (ISO 273 reprint) or 3.4/3.7 (Unbrako) | ISO values |
| Thread strength in aluminium | NASA formula gives about 770 lb for 10-32 at 1D. The Unbrako chart suggests a much stronger thread at 1D | NASA. The chart's alloy could not be read |
| Bolts with rivets | NASA: do not share load between them. FRCDesign: put at least one bolt in a riveted joint | Size the joint on rivets alone; the bolt is for alignment and backup |
| Chip gap | 1 drill diameter or 1/2 to 1-1/2 (both Carr Lane) | 1 diameter for aluminium |
| Gear velocity factor | 600 (Martin) or 1200 (Shigley) | Martin, more conservative |
| Hex torsion coefficient | Live Engineering Toolbox page shows .109; search copy shows .189 | .1877, from two numerical solutions; the handbook .189 is within 0.7 percent |
| Delrin modulus | 450 ksi (Delrin 150 sheet) or 350 ksi (reseller) | Grade datasheet |
| PAHT-CF Z strength | 47 or 64 MPa between sheet versions | 47 |
| 5052-H32 yield | 28 ksi typical or 23 ksi (Engineering Toolbox) | 23 for margins |
| Music wire G | 11.5 or 11.2 Msi | Use 11.5, then measure the spring |
| Gloves at a drill press | Prohibited (CMU, Washington) but listed as required in a [Berkeley sheet](https://me.berkeley.edu/wp-content/uploads/2020/09/Drill-Press-JSA.pdf) (search result) | Prohibited while the spindle turns |

## Unknown / could not verify

- Interference for a steel bushing in printed plastic. Needs a team test.
- Measured accuracy of hacksaw, chop saw, band saw, hand drill and step drill work.
- Socket and nut driver outside diameters, so tool clearance around nuts is not in the data. Measure the team's own sockets. Hex key arm lengths are in the Unbrako guide.
- Rivet nut strength, McMaster prices, WCP rivet part numbers and material. WCP product pages refused automated reads.
- Thin nylon locknut heights from an opened page.
- Tube twist and straightness limits, and the 2024 edition of the tolerance tables. The tables here are from 2009.
- Densities of 6063, 7075 and 4130 from an opened source. Fatigue data for all aluminium alloys.
- Long-term (creep) allowable stress for every plastic listed.
- Insert pull-out strength in printed parts.
- Constant force spring data. Extension spring maker data.
- Machinery's Handbook drill oversize table: found but its values could not be read.
