# 02. CAD kernel, viewer and supporting libraries

Phase 0 research, retrieved and measured 2026-12-25.

**How to read the numbers.** "Measured" means a script was run for this report on one machine: Apple M5 Pro (15 cores, 24 GB), macOS 27, Python 3.13.14, build123d 0.15.0, nanocct 8.0.2.2. Timings are single runs, so treat them as sizes, not benchmarks. Linux results come from a `python:3.13-slim` arm64 container on the same Mac. Windows was not tested. Test parts were real vendor STEP files (SDS MK4i with NEOs, REV NEO, NEO 550, NEO Vortex + SPARK Flex, SPARK MAX, plus one MAXPlanetary part, all downloaded by the sibling research tracks) and generated 1x2x1/8 in tubes and bolts.

**Test scene ("the robot scene").** 4 MK4i modules + 30 drilled 24 in tubes + 600 bolts = 1,022 placed leaves.

## Summary: what matters for the framework design

1. **bd_warehouse from PyPI does not work with build123d 0.15.** The resolver picked 0.3.0 because 0.4.0 is capped at `build123d<0.14`, while the older 0.3.0 has no upper cap. Version 0.3.0 still imports the old `OCP` binding, so its bearing, fastener, gear, thread and O-ring modules fail to import. It would not cover us anyway: it has no 10-32 nut, washer or button head screw and no inch bearing. **Write our own small hardware library.**
2. **The exact kernel can silently miss real overlaps.** For real threaded McMaster screws in tapped holes, OCCT's boolean returned 0 mm³ with no error in 3 of 3 cases checked, while a mesh boolean and an independent point test both found roughly 28 to 53 mm³. Make the mesh check (manifold3d) the primary one and use OCCT as a second opinion.
3. **Own the assembly graph. Do not use build123d `Compound` children as the robot model.** Moving a part inside an assembly leaves the parent's bounding box stale, a part silently leaves its first assembly when added to a second, joints do not stay connected, and STEP export overwrites instance names.
4. **Cache vendor parts as binary BREP, not STEP.** The MK4i STEP takes 3.9 s to import; the same shape as binary BREP loads in 0.09 s.
5. **Use processes, not threads, and never `fork`.** Kernel calls hold Python's global lock: 8 threads gave no speed-up, 8 spawned processes gave about 4x, and forking after kernel use hung.
6. **Write our own GLB exporter.** build123d's put 53,572 draw primitives in the robot scene. One mesh per distinct part gave 53 meshes, 5x faster export and a smaller file.
7. **Render with three.js in headless Chrome.** It works without a GPU on macOS and Linux and shares all code with the interactive viewer. Fallbacks: VTK for images, OCCT mesh-based hidden-line removal for SVG.
8. **Pin exact versions.** build123d calls 0.15.0 the last planned release before 1.0, and everything that now raises a `DeprecationWarning` is due for removal. nanocct's earliest PyPI release is from October 2026.

## 1. build123d 0.15 and the move to nanocct

### Versions and Python support

| Package | Version | Released | Python | Source |
|---|---|---|---|---|
| build123d | 0.15.0 | 2026-12-18 | >=3.12 | [PyPI](https://pypi.org/project/build123d/) |
| nanocct (OCCT 8.0.2) | 8.0.2.2 | 2026-12-14 | >=3.12, one abi3 wheel per platform | [PyPI](https://pypi.org/project/nanocct/) |
| bd_warehouse | 0.4.0 | 2026-10-07 | >=3.10,<3.15 | [PyPI](https://pypi.org/project/bd-warehouse/) |
| cadquery-ocp (old binding) | 8.0.1.1.0 | 2026-10-05 | >=3.11,<3.15 | [PyPI](https://pypi.org/project/cadquery-ocp/) |

nanocct ships wheels for macOS arm64/x86_64, Linux x86_64/aarch64 (manylinux_2_28), Windows x64 and WebAssembly. **Python 3.13 is a safe choice**: every Python library in section 10 except MuJoCo was installed on it for this report.

### What changed recently

From the [build123d release notes](https://github.com/build123d/build123d/releases):

- **0.11** dropped the VTK dependency.
- **0.12** added materials (`Shape.material`, mass from density) and removed older deprecated APIs.
- **0.13** moved to OCCT 8.0.1. **0.14** made empty results an empty shape instead of `None`, and renamed `Joint.connect_to` to `attach` and `project_to_viewport` to `drawing_view`.
- **0.15** replaced `OCP` with `nanocct`. It also added the sweep of a solid along a path, with a how-to on checking a motion for interference. `matrix_of_inertia` now uses material density (g and mm), so values change for shapes that have a material.

### What the binding change breaks

Code that only uses the build123d API is meant to be unaffected. Code that calls the kernel directly must change ([nanocct porting guide](https://github.com/build123d/nanocct/blob/main/docs/Porting.md)):

- `from OCP.gp import ...` becomes `from nanocct.gp import ...`.
- Values that OCCT writes into arguments now come back as results: `curve, first, last = BRep_Tool.Curve_s(edge)`.
- Old collection names such as `TColgp_Array1OfPnt` become `NCollection_Array1[gp_Pnt]`.
- `TopoDS.Face_s(x)` becomes `TopoDS.Face(x)`.
- 324 signatures changed again in 8.0.2.2 alone ([README](https://github.com/build123d/nanocct)).

Libraries still on `OCP` cannot exchange shapes with build123d 0.15. That includes CadQuery 2.8.0, which requires `cadquery-ocp<8.0` ([PyPI](https://pypi.org/project/cadquery/)).

### Two defects found while testing

- **Wrong colours on STEP import.** `import_step` caches colours under `hash(obj.TShape())` ([importers.py](https://github.com/build123d/build123d/blob/main/src/build123d/importers.py), read in the installed 0.15.0). In nanocct that hash follows the temporary Python object, not the shape: 200 different shapes gave 100 distinct hashes. In a small test file one uncoloured part came back black in one place and uncoloured in another, and correcting the key fixed it. Three vendor files were not affected. A search of the issue tracker found no report.
- **Re-meshing can return the old mesh.** build123d issue [#1646](https://github.com/build123d/build123d/issues/1646) (open) reports this for a tighter angular tolerance. Call `BRepTools.Clean_s(shape)` before refining.

nanocct issue [#6](https://github.com/build123d/nanocct/issues/6) (open) reports that its shape clean-up raises on a valid revolved solid.

### Import time (measured)

| Case | Time |
|---|---|
| Warm `import build123d` 0.15 | 0.73 to 0.82 s |
| Warm, build123d 0.13 on OCP | 1.1 s |
| First import in a fresh environment | 15 to 20 s |
| Same, installed with `uv pip install --compile-bytecode` | 9.3 s |

A warm import uses about 284 MB of memory, and a build123d environment is 495 MB on disk. A CLI should not import build123d for commands that do not need geometry.

### Copies and instancing (measured)

| Operation | Shares geometry? | Time |
|---|---|---|
| `copy.copy(part)`, `Pos(...) * part` | yes | 0.007 ms |
| `part.moved(...)` | yes | 0.015 ms |
| `copy.deepcopy(part)` | no | 0.5 ms |
| `mirror(part)` | no | 0.8 ms |

Building a `Compound` of 1,000 instances took 27 ms. Instancing works; the problems are in the assembly behaviour.

### Assembly behaviour (measured)

- **Stale parents.** After moving a part inside an assembly, the parent's bounding box did not change (114 mm reported, 1,100.5 mm after export). Reassigning `assembly.children` rebuilds it.
- **One parent only.** Adding the same object to a second `Compound` removes it from the first without a warning. Use `copy.copy`.
- **Joints are one-time placement.** `a.joints["x"].attach(b.joints["y"], angle=30)` moves `b` once. Moving `a` later leaves `b` behind. An out-of-range angle does raise `ValueError`.
- **Interference helper.** `Compound.do_children_intersect` compares every pair with a boolean on box solids and stops at the first hit (source read). It is not usable at robot scale.

### Saving and loading (measured)

| Method | 1,000-instance assembly | Keeps shared geometry? |
|---|---|---|
| `pickle` | 66.7 MB, about 0.4 s each way | no |
| BREP text | 0.27 MB, 7 ms write | yes |
| BREP binary | 0.17 MB, 0.8 ms write | not checked |

- A pickled `Location` is stored in 32-bit floats: a 1,234.57 mm offset came back 0.00002 mm off. That is harmless mechanically but breaks exact comparison and hashing.
- `import_brep` needs `binary=True` for binary files; without it the error is misleading.

### Threads and processes (measured)

30 tube builds with 40 hole cuts each:

| Method | Time |
|---|---|
| Serial | 5.4 s |
| 8 threads | 5.5 s (correct results, no speed-up) |
| 8 spawned processes, including start-up | 2.3 s |
| Same pool, second batch | 1.2 s |

- During meshing or a boolean, another Python thread ran at 0.1 to 0.3% of its normal speed. **A web server in the same process freezes while CAD runs.**
- `fork` worked before any kernel call and hung after one (stopped after 15 s, macOS).

## 2. Export formats

### STEP (measured)

- Shared geometry is preserved: 6 parts with 2 distinct shapes gave 2 solids in the file.
- **Instance names are lost.** build123d writes each instance's label onto the shared part too, so two bolts named `bolt-0` and `bolt-1` both came back as `bolt-1`.
- **The schema is always AP214.** Setting `write.step.schema` had no useful effect. AP242 works through `DESTEP_Parameters` when calling the writer directly.
- **`unit=Unit.IN` does not mean "save in inches".** It means "my numbers are inches", so a 100 mm plate came back 2,540 mm wide.
- Output is byte-identical between fresh processes with a fixed `timestamp`, but not for repeated exports in one process.

A short test writer using the kernel's document classes solved the naming: part names, instance names, colours, nested shared sub-assemblies and both schemas worked. One trap: `Box(...).solid()` carries a hidden location, and until it was moved into the instance placement that part lost its name and colour.

### GLB (measured on the robot scene)

| | build123d `export_gltf` | Own prototype |
|---|---|---|
| Export time (0.1 mm deflection) | 4.5 s | 0.9 s |
| File size | 21.0 MB | 12.5 MB, including CAD edge lines |
| Meshes / primitives | 1,022 / 53,572 | 53 meshes, two primitives each |
| Draw calls in three.js | 53,540 | 2,044, or 53 with instancing (repeated parts' edges off) |

build123d writes one primitive per CAD face and one mesh per instance. Its default deflection of 0.001 mm is far finer than a viewer needs, and exporting temporarily moves the shape and discards its mesh (source read).

### DXF, SVG, 3MF (measured)

- **DXF:** holes export as true `CIRCLE` entities with correct radius, on named layers, in mm or inch files. Move the section onto the XY plane first or it warns.
- **SVG:** true scale in mm. The page is slightly larger than the part (101.69 mm for a 101.6 mm plate) because of line width, so put a scale bar on drill templates.
- **3MF:** written by `Mesher`; volume matched to 7 parts per million. It carries a part number and is better than STL for print jobs.

### 2D drawings with hidden lines (measured)

| Part | Exact (`drawing_view`) | Mesh-based (`HLRBRep_PolyAlgo`) |
|---|---|---|
| Tube with 46 holes | 0.15 s | not run |
| Six drilled tubes | 0.9 s | not run |
| NEO motor (1,521 faces) | 44 s | 0.10 s |
| MK4i module | not finished after about 2 minutes | 2.2 s |

Use the exact method for parts we make and the mesh-based one for assemblies.

## 3. bd_warehouse

### Why the resolver chose 0.3.0

| Version | Requires | Result with build123d 0.15.0 |
|---|---|---|
| [0.4.0](https://pypi.org/pypi/bd-warehouse/0.4.0/json) | `build123d>=0.12.0,<0.14.0` | not allowed |
| [0.3.0](https://pypi.org/pypi/bd-warehouse/0.3.0/json) | `build123d>=0.11.1` | allowed, but broken |

With 0.3.0 on build123d 0.15, the modules bearing, fastener, gear, O-rings, open_builds, shaft_key and thread fail with `No module named 'OCP'`. Flange, pipe, retaining_ring and sprocket import.

Options:

| Option | Status |
|---|---|
| build123d 0.13.0 + bd_warehouse 0.4.0 | works (tested) |
| 0.3.0 with `OCP` redirected to `nanocct` | fasteners, bearings, threads and sprockets work; `SpurGear` fails (tested) |
| 0.4.0 with the same redirect | gear module fails to import (tested) |
| [GitHub `main`](https://github.com/build123d/bd_warehouse) | OCP removed on 2026-12-07 ([#92](https://github.com/build123d/bd_warehouse/pull/92)), requires `build123d>=0.14.0,<1.0.0`; read, not run |

### What it offers (0.4.0, listed from the installed package)

| Area | Content | Use for us |
|---|---|---|
| Fasteners | Mostly ISO/DIN metric. Inch: socket head cap screws (37 sizes including 10-32), pan head, internal-tooth washers | No 10-32 nut, plain washer or button head |
| Hole data | Clearance and tap drills. 10-32 tap: #21 or #18; #10 clearance: #5, #2 or B | Useful cross-check |
| Bearings | Metric only | No 1/2 in hex or inch bearings |
| Sprockets | Any pitch and tooth count; 16T #25 in 0.09 s, valid solid | Useful reference |
| Gears | Spur, helical, rack, worm | Possible later |
| Threads | ISO, ACME, trapezoidal, bottle, BSPP | Printed threads only |
| Others | Flanges, pipe, O-rings, retaining rings, shaft keys, OpenBuilds parts, heat-set inserts | Heat-set insert data is useful |

A real thread raised a 10-32 screw from 15 to 263 faces. Use plain cylinders for catalog fasteners.

Known data problems are open in the tracker, for example ISO countersunk screw columns that hold DIN sizes ([#95](https://github.com/build123d/bd_warehouse/issues/95)).

[py_gearworks](https://pypi.org/project/py-gearworks/) 0.0.26 requires only `build123d>=0.12.0` and is worth a look for gears; it was not tested.

## 4. Interference checking

### One pair at a time (measured)

Meshes at 0.1 mm deflection. "Depth" is `2 x volume / surface area` of the overlap, which approximates its thickness.

| Case | FCL | Mesh boolean (manifold3d) | OCCT boolean | OCCT distance |
|---|---|---|---|---|
| Tubes touching face to face | hit, 0.2 ms | 0 mm³, 0.6 ms | 0 mm³, 3 ms | 0 mm, 36 ms |
| Tubes overlapping 0.10 mm | hit, <0.1 ms | 3,096.75 mm³, depth 0.0998 mm, 2 ms | 3,096.77 mm³, 7 ms | 0 mm, 36 ms |
| Tubes 0.10 mm apart | miss, <0.1 ms | gap 0.100 mm, 0.5 ms | 0 mm³, 3 ms | 0.1000 mm, 36 ms |
| Bolt in clearance hole | miss, 0.2 ms | gap 0.076 mm, 3 ms | 0 mm³, 2 ms | 0.0762 mm, 7 ms |
| 20T and 40T gears in mesh | miss, 0.3 ms | gap 0.004 mm, 3 ms | 0 mm³, 31 ms | 0.0039 mm, 1,774 ms |
| MK4i largest part and tube, overlapping | hit, <0.1 ms | 3,438 mm³, 4 ms | 3,431 mm³, 97 ms | 0 mm, 23 ms |

FCL and OCCT distance cannot separate touching from overlapping: both say "contact" for each.

### Robot scene, 1,022 parts (measured)

| Step | Time | Left after it |
|---|---|---|
| Mesh the 53 distinct parts, build collision data | 1.2 s, cacheable | |
| Bounding boxes, all 521,731 pairs in numpy | 6 ms | 2,787 pairs |
| FCL mesh collision | 121 ms | 911 pairs |
| manifold3d overlap on those | 1.8 s | 636 overlaps, 275 contacts |
| manifold3d without the FCL step | 3.2 s | |
| OCCT boolean, one of each of 47 pair types | 60 s (median 0.36 s, worst 11 s) | |

A separate motion check, a 12 in arm swept through 91 positions past an MK4i, took 1.9 s.

### OCCT reported no overlap where there was one

18 of the 47 pair types had mesh overlap above 1 mm³ but exactly zero from OCCT. Some were only contact artefacts. Three screw-in-tapped-hole cases were checked with a third method: random points tested with the kernel's own inside/outside classifier.

| Pair | Mesh boolean | Point test | OCCT boolean |
|---|---|---|---|
| Shoulder screw in wheel mount | 52.7 mm³ | 50.5 ± 3.4 | 0.00 |
| 10-32 x 1.5 screw in NEO | 42.7 mm³ | 39.0 ± 3.5 | 0.00 |
| 1/4-20 screw in center column | 27.6 mm³ | 30.8 ± 3.7 | 0.00 |

All shapes passed OCCT's validity check, no error was set, and only one of the three set a warning. Fuzzy tolerance did not help; one setting returned 796 mm³.

### Telling contact from overlap

A round part in a same-size bore shows a small false overlap because both are faceted. **Refining the mesh separates the cases:** a false overlap shrinks, a real one stays.

| Pair | Depth at 0.1 mm | at 0.02 mm | at 0.005 mm | Verdict |
|---|---|---|---|---|
| Bearing in main plate | 0.022 | 0.0035 | 0.0011 | contact |
| Bearing in pulley | 0.030 | 0.0056 | 0.0009 | contact |
| 10-32 screw in NEO | 0.370 | 0.369 | 0.370 | real (thread) |
| Belt on pulley | 0.628 | 0.657 | 0.872 | real (as modelled) |

### Vendor CAD is not clean

- The MK4i file contains all its alternative gear pairs at once, overlapping each other, plus screws and belts that overlap by design. Never report interference inside one vendor component.
- 2 of 177 distinct vendor solids did not form a closed mesh (one in the Vortex file, one in the SPARK MAX file), and manifold3d raises an error for them. One Vortex solid also fails the kernel's validity check.
- Vendor motors are often solid blocks, so their CAD volume cannot give mass.

### Recommended pipeline

1. **Skip list:** pairs inside one vendor component, and declared contacts (threads, press fits, gear mesh, belts).
2. **Boxes:** numpy on cached, transformed bounding boxes.
3. **Mesh volume:** manifold3d volume and depth. Add FCL as a pre-filter only if step 3 becomes slow; its broad-phase callback returned new Python objects, so they could not be matched back to our parts by identity.
4. **Refine:** if depth is under about 0.15 mm, re-mesh both at 0.02 mm. If depth drops several times, call it contact. (0.15 is an estimate that sits between the contact and overlap cases above.)
5. **Clearance:** `min_gap` for pairs that declare a minimum clearance.
6. **Second opinion:** OCCT boolean in a worker process with a time limit. A zero from OCCT never clears a mesh overlap.
7. **No closed mesh:** fall back to FCL and OCCT and mark the result "needs review".

## 5. Headless rendering

### Comparison

| Option | Result |
|---|---|
| **three.js 0.188 in headless Chrome** | Works with and without GPU on macOS, and without GPU in a Linux container. Shares all code with the viewer |
| **VTK 9.7.3 / PyVista 0.49.3** | Works on macOS. On Linux it fails in a bare slim image and works after installing Mesa's `libegl1` packages. Reads our GLB |
| **pyrender 0.1.45** | Last release 2021. Rendered on macOS; failed on Linux with its default dependencies, for both EGL and OSMesa. Avoid |
| **OCCT hidden-line SVG** | No graphics stack needed. See section 2 |

### Timings, 1600 x 1200 (measured, load to screenshot unless noted)

| Scene | Mac GPU | Mac, software | Linux container, software |
|---|---|---|---|
| Robot, build123d GLB | 1.1 s | 5.3 s | not run |
| Robot, own GLB, instanced | 0.2 s | 3.0 s | 3.0 s |
| Robot with capped section cut | 0.3 s | 7.2 s | 7.0 s |
| One MK4i, own GLB | not run | not run | 1.8 s |
| Robot in VTK, first frame only | 0.4 s | not run | 0.6 s |

Browser launch adds about 0.15 s.

### Notes

- Software rendering needs explicit flags. Chromium's [SwiftShader document](https://chromium.googlesource.com/chromium/src/+/main/docs/gpu/swiftshader.md) says automatic fallback is deprecated and gives `--enable-unsafe-swiftshader`, for trusted content only. Our own pages qualify. The working set here was `--use-angle=swiftshader --enable-unsafe-swiftshader`.
- Playwright can drive an installed Chrome (`channel="chrome"`) or download a small headless browser with `playwright install --with-deps --only-shell chromium` ([docs](https://playwright.dev/python/docs/browsers)). The slim image also needed `libatomic1`.
- VTK falls back from X11 to EGL to OSMesa on Linux, and to OSMesa on Windows with old drivers ([VTK 9.4 notes](https://docs.vtk.org/en/v9.4.1/release_details/9.4/support-runtime-opengl-window-selection.html)). No separate EGL or OSMesa wheel is needed; [PyVista's guide](https://docs.pyvista.org/getting-started/installation.html) says the stock wheel works headless with `libegl1` from VTK 9.5. VTK does not support OSMesa on macOS ([docs](https://docs.vtk.org/en/latest/advanced/runtime_settings.html)).

**Recommendation:** three.js through Playwright as the main renderer, VTK as the optional light fallback, mesh-based hidden-line SVG where no graphics stack exists.

## 6. Viewer: reuse or write our own?

[three-cad-viewer](https://github.com/bernhard-42/three-cad-viewer) 5.2.2 (MIT, bundles three 0.187.0) is mature. Its [change notes](https://github.com/bernhard-42/vscode-ocp-cad-viewer) describe GPU picking of faces, edges and solids, mesh-based measurement, and capped section cuts that scale to large assemblies. [ocp_viewer](https://pypi.org/project/ocp-viewer/) 1.4.0 (Apache-2.0) wraps it as a standalone server. It imported on build123d 0.15, and its tessellator reduced 4 MK4i modules to 51 unique meshes in 2.5 s.

| Need | three-cad-viewer | Own three.js viewer |
|---|---|---|
| Show a shape while coding | ready now | not worth building |
| Load a published GLB | uses its own JSON shape format | native |
| Robot data per part (part number, mass, warnings) | would need a fork | native |
| Drill guides, validation and season-rule overlays | would need a fork | native |
| Same code for headless images | possible, not tested | proven here |

**Recommendation: use both.** Use `ocp_viewer` during development and write a small viewer for the robot. Building blocks, all checked:

- **Instancing:** one `InstancedMesh` per part and colour gave 53 draw calls.
- **Section view:** clipping plane with stencil caps worked, including in software mode. With one shared cap material every part gets the same cut colour.
- **Picking:** store the first triangle index of each CAD face in the GLB and map a hit triangle back to a face. [three-mesh-bvh](https://registry.npmjs.org/three-mesh-bvh/0.10.1) 0.10.1 supports three >=0.159. The table was written, but picking was not tested.
- **Measurement:** compute from exact geometry in Python where possible and store hole centres, axes and diameters beside the GLB.
- **Live reload:** watch the output folder and send a message to the page. Not built.

Other viewers ([yacv-server](https://pypi.org/project/yacv-server/) 0.13.0, [jupyter-cadquery](https://pypi.org/project/jupyter-cadquery/) 5.4.0, [viser](https://pypi.org/project/viser/) 1.1.1, [pygfx](https://pypi.org/project/pygfx/) 0.18.0) were not evaluated beyond their package data.

## 7. STEP with Onshape, Inventor and SolidWorks

| Tool | STEP versions | What its documentation says | Source |
|---|---|---|---|
| Onshape | AP203, AP214, AP242 | "geometry and face color only", for part and assembly import | [Onshape help](https://cad.onshape.com/help/Content/translation.htm) |
| Inventor 2027 | AP203E2, AP214, AP242 | AP242 supports part and assembly PMI (dimensions and tolerances in the model) | [Autodesk help](https://help.autodesk.com/cloudhelp/2027/ENU/Inventor-Help/files/GUID-AF41FA87-7588-4698-9C41-756A01EBE7F4.htm) |
| SolidWorks | AP203, AP214; AP242 limited | Third party: AP203 has no colours, AP214 has colours, AP242 files need an MBD licence | [Visiativ](https://mycad.visiativ.com/en/knowledge-center/tutorials/solidworks-tutorials/differences-step-ap203-ap214-ap242-solidworks) (provisional) |

- **Use AP214 by default.** All three accept it, it carries colours, and it is OCCT's default. Offer AP242 as an option.
- STEP carries no parameters, joints, mates or engineering data. Keep those in our own JSON.
- Onshape users have reported random or missing colours on STEP import ([forum](https://forum.onshape.com/discussion/25015/having-issues-with-importing-step-files-with-colors-random-colors-are-assigned-to-parts), seen as a search extract).
- Onshape exports STEP in metres unless a custom unit is chosen ([help](https://cad.onshape.com/help/Content/exporting-files.htm)). Rely on the unit stored in the file, and check overall size on every import.

## 8. Simulation

| Tool | Version | Good for | Limits |
|---|---|---|---|
| [WPILib simulation](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/physics-sim.html) | [2027.1-1.0-beta](https://github.com/wpilibsuite/allwpilib/releases) (2026-12-19) | Elevator, arm, flywheel and drivetrain models for robot code | No contact between parts |
| [AdvantageScope](https://docs.advantagescope.org/more-features/custom-assets) | [26.0.2; 27.0.0-beta-2](https://github.com/Mechanical-Advantage/AdvantageScope/releases) | Viewing robot poses in our CAD | Display only |
| [MuJoCo](https://mujoco.readthedocs.io/en/stable/overview.html) | 4.2.0 | Mechanism dynamics, loads, game piece contact | Meshes collide as their convex hull; closed loops need equality constraints |
| [Rapier](https://pypi.org/project/rapier3d/) | Python 0.36.1; npm 0.21.0 | Contact simulation inside the web viewer | 32-bit floats |
| [Project Chrono](https://github.com/projectchrono/chrono) | [10.0.0](https://github.com/projectchrono/chrono/releases), Python through [conda-forge](https://anaconda.org/conda-forge/pychrono) | Flexible bodies, detailed contact | Its STEP module supports OCCT [7.9.2 and 7.9.3](https://api.projectchrono.org/module_cascade_installation.html), not our 8.0 |

**AdvantageScope robot format.** A folder named `Robot_<name>` holds `config.json`, `model.glb` (fixed parts) and `model_0.glb`, `model_1.glb` and so on, one per moving mechanism. The config lists `rotations` and `position` (metres and degrees) and, for each component, `zeroedRotations` and `zeroedPosition` that bring it to the robot origin. The app simplifies meshes automatically; put `NOSIMPLIFY` in a mesh name to protect it. Its [conversion guide](https://docs.advantagescope.org/more-features/gltf-convert) says to merge faces within a part, which our exporter already does.

**Recommended abstraction.** Keep one neutral mechanism model and write exporters from it:

- **Links:** mass, centre of mass, inertia, visual mesh, simple collision shapes.
- **Joints:** type, axis, limits, and couplings such as gear ratios.
- **Actuators:** motor type and count, ratio, current limit.
- **Exporters:** AdvantageScope first, then MuJoCo's MJCF. Add URDF only on demand: MuJoCo's [docs](https://mujoco.readthedocs.io/en/stable/modeling.html) note it covers a subset of their model and has no actuator model.

No physics engine is needed for the first release.

## 9. Engineering libraries

| Library | Result | Advice |
|---|---|---|
| Own functions | 1x2x1/8 in tube: Ixx 0.33171, Iyy 0.10514 in⁴ | Use for beams, tubes, shafts and bolts |
| [sectionproperties](https://pypi.org/project/sectionproperties/) 3.10.2 | Same Ixx and Iyy to 14 digits. Torsion constant 0.2571 in⁴ against 0.2447 from the thin-wall formula (4.8% lower). Pulls in matplotlib, scipy and shapely | Test-only dependency to verify our functions |
| [pint](https://pypi.org/project/Pint/) 0.26.2 | Catches unit mistakes. 3.3 µs per multiplication against 0.02 µs for a float | Use when reading data files, not inside calculations |
| [bd_materials](https://pypi.org/project/bd-materials/) 0.2.6 | Installed with build123d. Its aluminium entry is the generic `aluminum` | Appearance only. Keep our own alloy strengths with sources |

## 10. Recommended stack

| Role | Package | Version |
|---|---|---|
| Language | Python | 3.13 |
| CAD | build123d | 0.15.0 |
| Kernel binding | nanocct | 8.0.2.2 |
| Arrays | numpy | 2.5.5 |
| Interference | manifold3d | 4.0.0 |
| Collision pre-filter (optional) | python-fcl | 0.7.0.11 |
| Mesh utilities, tests | trimesh | 5.2.6 |
| DXF checks | ezdxf | 1.4.5 |
| Unit parsing | pint | 0.26.2 |
| Section checks (tests only) | sectionproperties | 3.10.2 |
| Viewer | three | 0.188.0 |
| Viewer picking | three-mesh-bvh | 0.10.1 |
| Viewer build | vite / typescript | 8.4.6 / 7.1.2 |
| Headless rendering | playwright | 1.66.1 |
| Image fallback (optional) | vtk | 9.7.3 |
| Developer viewer | ocp-viewer | 1.4.0 |
| Physics (later) | mujoco | 4.2.0 |

Versions were read from PyPI and the npm registry on 2026-12-25. Vite and TypeScript were not tested here.

**Licences.** build123d is Apache-2.0. The nanocct wheel also contains OCCT under LGPL-2.1 with an exception. Two packages seen in the search are AGPL and should be avoided unless that is acceptable: gmsh 5.0.0 and draftwright 0.6.1.

## Implications for the framework

1. **Part, instance and assembly classes of our own.** A part holds geometry at the origin with no hidden location, a content hash and metadata. An instance holds an id, a part reference and a placement. World positions are computed on demand. Build a `Compound` only at export.
2. **Our own mate solver.** Use build123d joints at most as a source of coordinate frames. Store connections so that moving one part moves what is attached.
3. **One kernel adapter module.** Only this module may import `nanocct`. nanocct's signatures are still changing and build123d 1.0 is next.
4. **Lock and test.** Pin exact versions. Run tests with `DeprecationWarning` as an error for our own code. Do not depend on bd_warehouse; if it is added later, require a version above 0.4.0 so the resolver fails loudly instead of going back to 0.3.0.
5. **Vendor import step.** Convert each vendor STEP once: check size, count solids, test validity and closed mesh, record problems, and save binary BREP and mesh under a content hash. Do not trust imported colours until the hash defect is fixed.
6. **Worker processes.** Run CAD in a `spawn` pool, separate from the web server. Pass file paths or BREP bytes, never pickled assemblies.
7. **Our own STEP writer.** Part number as the part name, instance id as the instance name, colour on the part, AP214 by default, fixed timestamp, one fresh process per export for repeatable files.
8. **Our own GLB writer.** One mesh per part and colour, CAD edges as lines, instance ids in the node data, a face table for picking. The same file feeds the viewer, headless images and, split by mechanism, AdvantageScope.
9. **Interference as in section 4.** Every reported overlap should list volume, depth, method and mesh tolerance. Catalog entries need a list of allowed internal overlaps.
10. **Hardware library.** Generate 10-32 screws, nuts and washers, hex bearings, sprockets and pulleys from our catalog data, with plain cylinders for threads.
11. **Drawings.** Exact hidden-line views for made parts, mesh-based for assemblies. Test a printed 1:1 template against a ruler before relying on it.
12. **Continuous integration.** Linux with Playwright's headless browser and software rendering. Allow several seconds per image. Compile bytecode when installing.

## Conflicts between sources

- **AP242 in SolidWorks.** The third-party guide says AP242 needs an MBD licence; the official help page could not be read. Trust neither fully; AP214 avoids the question.
- **`write.step.schema`.** OCCT's [STEP guide](https://occt3d.com/dev/doc/overview/html/occt_user_guides__step.html) says this setting selects AP242 and that the writer's model must be renewed after changing it. With build123d's exporter it did not work here. Trust the measurement; use `DESTEP_Parameters`.
- **Default AP214 variant.** The same guide lists AP214CD as the default. nanocct 8.0.2.2 reports AP214IS. Trust the installed library.
- **OCCT boolean against mesh boolean.** See section 4. Trust the mesh result, which the point test supports.
- **Where bd_warehouse stands.** PyPI has no release for build123d 0.14 or later; GitHub `main` supports it. A new release may appear soon.

## Unknown / could not verify

- Behaviour and speed on **Windows**, for everything in this report.
- Whether Onshape, Inventor and SolidWorks keep **part names, instance names and nested assemblies** from our STEP files, and whether Onshape shows a colour set on a whole part rather than on faces. No access to these tools; test with one small file.
- Official SolidWorks help on STEP: the pages load by script and returned no text.
- Whether `fork` also hangs on Linux, and whether OCCT's missed overlaps occur there.
- **Why** the OCCT boolean fails on the threaded screws. Only three pairs were confirmed with the point test; the other zero results were not individually resolved.
- Whether bd_warehouse `main` runs on build123d 0.15. Only its source was read.
- Picking, measurement and live reload in our own viewer: designed, not built.
- Memory use for a full robot with many different vendor parts. Only one swerve module type was in the scene.
- A size limit for AdvantageScope models: none is given in its documentation.
