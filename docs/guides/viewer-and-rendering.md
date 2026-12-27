# Looking at a design

There are two ways to look at an assembly:

- **The viewer** is a page in your browser. Use it to explore, measure and move joints.
- **The renderer** writes PNG files without anyone at the screen. AI agents use it to check their own work.

Both draw with the same code, so an agent and a student see the same thing.

## Conventions

The robot's axes are +X forward, +Y left and +Z up. Views are named for the side you stand on.

| View | You look from | In the picture |
|---|---|---|
| `front` | the front | robot left is on the right |
| `back` | behind | robot left is on the left |
| `left` | robot left | forward is to the left |
| `right` | robot right | forward is to the right |
| `top` | above | forward is to the right, robot left is up |
| `bottom` | below | forward is to the right, robot left is down |
| `iso` | front right, above | |
| `iso_back` | back left, above | |

Every picture has the axes at the lower left, a scale bar in inches and mm, and a heading:

- the design, with the settings that were changed. A design that is wrong on purpose says `DO NOT MAKE`;
- the joints that are away from home, or `every joint at home`. One outside its limits comes first, and says so;
- a warning when shapes are simplified or incomplete, or masses are missing.

## The viewer

```sh
uv run frc-cad viewer demo_elevator                    # opens the page; Ctrl+C stops it
uv run frc-cad viewer demo_elevator --set travel=800   # another size, beside the first one
```

Leave it running while you work. When you save a file of the design, it builds and checks the design again, and
the page shows the result. Your camera, hidden parts and joint positions stay. If you save the design again before
it is ready, the older version is given up. So a design that never ends needs only a correction, not a new start.

**Read the top line before you trust the picture.** It gives the name of the assembly, what you typed for the
design, the settings that were changed, and the state of the model:

| The page says | Meaning |
|---|---|
| `Built 14:32:05` | You see the newest version, made at that time |
| `Building…` | You changed something. Until it is ready, you see the version before, and its findings. After 20 s it says how long it has taken |
| `Build failed` | The newest version has a mistake. The page shows the message, and you see the version before |
| `Viewer stopped` | The program was closed, so the page no longer follows your changes |
| `This page could not start` | A file of the page did not arrive, or the browser cannot draw in 3D. It says which. Press `Load it again` |

Each viewer keeps its model to itself. So two of them can show two sizes of one design, and another `frc-cad`
command never changes what you see. A page that is still open when you start another viewer on the same address
loads that one.

Above the findings, **What the design says to its builder** opens the design's own notes. A note that starts with
`DO NOT MAKE` is always open, in red.

From Python, show any GLB file:

```python
from pathlib import Path
from frccad.export.glb import write_glb
from frccad.viewer import serve

glb = write_glb(robot, Path("out/robot.glb"))
serve(glb)  # opens the page; Ctrl+C stops it
```

The page follows the file when it is written again. If the new file is broken, the page says so and keeps the old
model. A GLB file remembers its pose, `write_glb(robot, path, pose="raised")`, and the page opens in it.

The server answers only this computer, and the page needs no internet.

| Action | How |
|---|---|
| Turn, pan, zoom | drag, right-drag, scroll |
| Select | click a part or its name in the tree |
| Standard views | `1` to `8`, in the order of the buttons |
| Fit | `F` |
| Perspective on or off | `P` |
| Measure | `M`, then click two places |
| Hide, isolate, see-through | `H`, `I`, `T` |
| Show all | `A` |
| Clear the selection, or stop measuring | `Esc` |

**Measuring** takes what you see, on the face that you click:

- Click on a face, and it snaps to a corner or a hole centre **in that face**.
- Click in a hole, and it takes **the middle of the hole**: at the edge that is nearest to you, or on the flat floor
  when you click on that. The middle must be in the picture.
- So for the depth of a counterbore, a bearing seat or a hole that does not go through, click beside the hole, then
  on its floor, and read `Between faces`. A smaller hole in the floor is a hole of its own.
- With a screw, a bearing or a shaft in the hole, it takes the same middle, at the height of the end that you click
  on. For the spacing of two such holes, read `Along the faces` when the page shows it.
- A screw head that lies on a plate covers its hole, and a click on the head can take a corner of its socket. Isolate
  the plate, and click in the holes.
- Of holes behind each other, as for one screw through two plates, it takes the nearest one. The lines under the
  number say which part that is.
- Through an opening more than three times as wide as the hole behind it, click in that hole when you see its whole
  edge. When part of the edge is hidden, and the two are not in line, the page takes nothing and says that it cannot
  tell which hole you mean.
- A click beside that hole takes the centre of the opening. To measure anything else behind an opening, hide the part
  with the opening, or zoom in until the middle of the opening is outside the picture. A see-through part still takes
  the click.
- **Read the lines under the number.** They name both places, such as `hole centre, Ø 0.201 in (5.11 mm), in the
  top face of front_rail (faces up, at Z = 3.750 in (95.25 mm))`. If a line names another hole or face than you
  meant, zoom in and click again.
- Two places in different faces usually give a slanted distance, and then the page says so. When the faces are
  parallel, it also gives the distance between the faces and the distance along them.
- Click just outside a part, and it takes the nearest corner or round edge. No face was clicked then, so the line of
  a corner gives its X, Y and Z. When the page cannot tell whether the distance is slanted, it says that too.
- A click where nothing is within 12 pixels takes nothing, and the page says so.
- `about` means that one place is on a curved face, where the picture can be 0.1 mm off. Do not drill to it.
- In a section, only what is still drawn counts, and you can click the corners of the cut face.
- Distances are those of the assembled robot, also while the exploded view draws the parts apart.
- The number follows a joint that moves. It is cleared, and the page says why, when the shape of a measured part
  changes, or when the part is hidden or cut away.

A measurement checks a drawing and does not replace it. Drill from the drill guide.

**Size** of a part is along its own sides, as you would hold it. **Overall size** of several parts is along the
robot's axes in the pose that you see. `about` means that it ends at a curved surface, which can be 0.1 mm off
at each end.

**Section** cuts the model on X, Y or Z and hatches the cut faces. In the exploded view the position of the cut
belongs to the picture and not to the robot. **Yellow means two parts occupy the same space.** Parts that only
touch show no yellow. A screw in a tapped hole is yellow at its thread, and that is normal: the screw is drawn
at its full diameter, and the hole at the size of the tap drill. An overlap thinner than about two pixels hides
under the outline, so zoom in, or use `close_up`. No yellow in a picture does not prove that parts are clear of
each other: the interference check does that.

**Findings** lists the check results stored in the file, and says how many of the checks ran. Click one to
colour its parts and fly to it. The robot takes the pose that the finding is about, which is home when it names
none. The ring that marks the place goes away when you move a joint, because the place is right only in that
pose. "Not checked" means that no check ran, as with `viewer --no-check` or after `build`.

**Keep-out zones** and **Size limits** are boxes in the menu `Show`. Red boxes are space that a part needs, and
they are hidden together with the part. Blue-green ones are the size, height and extension limits of the season.
They are off at first, and are there only when the design names a season and stands on the floor. Otherwise the
menu says `Size limits: none in this model`, which does not mean that the rules set no limit. The boxes help you
to look. Only the checks judge.

**Centre of mass** appears only when every part has a mass. Otherwise the page says how many are missing.

## The renderer

```python
from pathlib import Path
from frccad.viewer import close_up, contact_sheet, render, travel

render(robot, ["iso", "front"], Path("out"))  # out/iso.png and out/front.png
contact_sheet(robot, Path("out/sheet.png"))  # iso, front, right and top in one picture
travel(robot, "arm/pivot", Path("out/pivot.png"))  # six positions of one joint; what stands still is pale
close_up(robot, finding, Path("out/clash.png"))  # outside, then cut on X, Y and Z at the problem
```

The first argument is an `Assembly` or the path of a GLB file. `close_up` takes a `Finding` or an `Overlap`.

Start with a contact sheet. Then use `close_up` for each finding and `travel` for each joint. `travel` looks along
the axis of a joint that turns, and from the side of one that slides. When other parts hide the movement there,
it takes the side that shows it best, and it goes closer when what moves is small. Pass `view="bottom"` for
another side. The heading says so when a different side shows more, or when nothing seems to move.

All four accept these options:

| Option | Meaning |
|---|---|
| `size` | pixels, `(width, height)`; for a sheet, the size of each picture in it |
| `pose` | a configuration name, or joint values such as `{"arm/pivot": 45}` |
| `isolate`, `hide` | lists of parts to show alone, or to leave out |
| `highlight` | list of parts to colour; the rest fade |
| `section` | `"y"` cuts through the middle, `"y=25.4"` cuts at 25.4 mm |
| `explode` | `0` is assembled; `1` doubles each part's distance from the middle |
| `overlays` | boxes to draw, replacing those stored in the file |
| `style` | `"shaded"`, `"xray"` or `"lines"` |
| `show` | any of `"axes"`, `"boxes"`, `"interfaces"`, `"mass"` |
| `perspective` | off by default, because the scale bar is exact only without it |
| `dark` | dark background |
| `about` | more words for the heading. `frc-cad render` puts `design.label` there: the design and its settings |
| `lod` | `LOD.DETAILED` uses the makers' CAD that you downloaded |

Name parts by path (`"arm/motor"`), by subassembly (`"arm"`) or by pattern (`"frame/rail_*"`). A name that
matches nothing is an error, so a typing mistake cannot give you a misleading picture. So is an unknown style or
pose, a number that is not finite, and a cut that misses everything that is shown.

`frc-cad render --problems 3` draws a close-up of each of the worst findings. A close-up has a pose and cuts of
its own, so `--pose`, `--section` and `--explode` do not change it. When `--isolate` or `--hide` leaves out the
parts of a finding, there is no picture of it. In both cases the answer has a warning.

The legend names the first few parts in colour, and says how many more there are.

For another direction, pass `View("under", eye=(1, 1, -1))`. `eye` points from the model towards you. To choose
which side of a cut is removed, pass `Section("y", 25.4, remove="+")`.

### Browser

The renderer uses Chrome, Chromium or Edge, whichever it finds first. Set `FRCCAD_BROWSER` to the full path of
the program to choose one. It starts its own hidden copy with a temporary profile and never touches your open
windows. The copy closes when Python exits, or when you call `stop_rendering()`.

A Linux container also needs a font package, or labels are blank.

## Findings and overlays in the file

`write_glb` stores whatever you pass as `extras` beside the parts. `viewer_extras` builds what the viewer reads:

```python
from frccad.viewer import Overlay, viewer_extras, zones

limit = Overlay("starting size", (-400, -400, 0), (400, 400, 1000))
report = design.validate()  # a frccad.design.Design; or frccad.checks.suite.validate(robot)
extras = viewer_extras(report, [limit, *zones(robot)], settings=design.settings, design=design.target)
write_glb(robot, path, extras=extras)
```

Pass the whole report, because the page then says which checks ran. A list of findings works too, and the page
says that it does not know. Without findings it says "Not checked".

`zones(robot)` makes a keep-out box for every `Zone` interface that a part declares.

They are stored in `scenes[0].extras.frccad`. Lengths are in mm.

| Key | Value |
|---|---|
| `pose` | the joint values that the file was written at |
| `design` | what to type for this design, such as `demo_roller`; empty when nobody said |
| `notes` | what the design says to its builder, as a list of text |
| `settings` | the parameters that were changed, as text; missing when nobody said |
| `findings` | see below; missing when no check ran |
| `checks` | `ran`: the number of things that each check looked at. `not_run`: the names of the others |
| `overlays` | see below |

`overlays` is a list of:

| Key | Value |
|---|---|
| `name` | the label |
| `kind` | `"envelope"` (stay inside) or `"keep_out"` (stay out) |
| `min`, `max` | opposite corners, `[x, y, z]` |
| `frame` | 12 numbers: the top three rows of the 4x4 matrix that places the box, row by row |
| `part` | a part's path if the box moves with that part, otherwise `null` |

`findings` is a list of:

| Key | Value |
|---|---|
| `severity`, `message`, `fix`, `check` | text from the `Finding` |
| `parts` | list of part paths |
| `at` | `[x, y, z]` in the robot's frame, or `null` |
| `pose` | the joint values at which the problem occurs |

## Speed

Measured on an Apple M5 Pro:

| | 16 parts | 3,000 parts |
|---|---|---|
| First picture, with browser start | about 1.2 s | |
| Each further 1200 x 900 picture | about 0.01 s | about 0.03 s |
| Viewer, time per frame at 1920 x 1080 | | 6.5 ms |

Without a graphics processor the browser draws in software. Sixteen parts still take well under 0.1 s, but
3,000 parts take about 4.5 s per picture. Use `isolate` there.

## Limits

- A cut face is left open if the part's mesh has a gap in it.
- Exploding moves parts straight out from the middle. It does not follow the assembly order.
- Measuring uses the display mesh. Corners and the edges of holes are exact, and curved faces can be 0.1 mm off.
- Measuring gives distances and no angles.
- The colour of a part does not tell its material. Click the part, and the page lists the material if it is known.
- The page cannot load the field. Game pieces appear only when the design contains them.
- If another file changes than the design and the files that it names, a build that runs goes on to its end
  first.
- A design that never ends on its very first build keeps `frc-cad viewer` from opening the page. Stop it with
  Ctrl+C.

## Changing the code

Everything is in `src/frccad/viewer/`. There is no build step: edit a file in `static/` and reload the page.

| File | Job |
|---|---|
| `headless.py` | the rendering functions |
| `browser.py`, `keeper.py` | start and control the hidden browser, and clean up after it |
| `server.py` | the local web server and `serve`; it tells the page the state of the model |
| `../cli/watching.py` | builds the design again after a change, and tells the server how that goes |
| `overlays.py` | overlays and stored findings |
| `static/model.js` | reads the GLB and calculates poses and masses |
| `static/stage.js`, `shaders.js` | draw the parts, edges and sections |
| `static/annotate.js` | draws headings, axes, scale bar and labels |
| `static/render.js` | the renderer's page |
| `static/app.js`, `tree.js`, `measure.js` | the viewer's page |
| `static/vendor/three/` | three.js; see `src/frccad/viewer/static/vendor/three/VENDORED.md` before updating it |

Run the tests with `uv run pytest tests/test_viewer.py tests/test_watching.py`. After changing how something
looks, also render a real assembly and look at the pictures.