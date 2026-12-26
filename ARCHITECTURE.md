# Architecture

`frccad` turns a robot described in Python into checked geometry, drawings, drill guides and lists. This
page explains how the pieces fit and which rules hold everywhere. `DECISIONS.md` records why.

## The idea in one paragraph

A **part** is a small set of parameters. It offers named **interfaces**: a face, a hole pattern, a bore, a
shaft. An **assembly** joins parts by those interfaces, so designs contain few hand-calculated
coordinates. Geometry is built only when something needs it, and is cached under a fingerprint of the
part. **Checks** read the assembly and report findings. **Fabrication** reads the same hole list the CAD
uses, so a drill guide cannot disagree with the part.

## Layers

Each layer may import the ones above it in this table, and never the ones below.

| Layer | Package | Job |
| --- | --- | --- |
| Values | `units`, `values` | One unit system. Numbers that carry a source and a status. |
| Core | `core` | Frames, interfaces, parts, assemblies, joints, geometry cache. |
| Data | `catalog`, `team`, `inventory`, `seasons` | What exists, what the team can do, what it owns, what the rules say. |
| Library | `parts` | Parametric stock, bought components, printed parts. |
| Engineering | `calc`, `select` | Formulas, and choosing belts, chains, gearboxes and fasteners. |
| Composition | `generators` | Rollers, pivots, drivetrains and other common patterns. |
| Judgement | `checks`, `rules` | Validation and season rules. |
| Output | `fab`, `export`, `viewer`, `sim` | Shop packages, files, pictures, simulation models. |
| Entry | `cli` | The `frc-cad` command. |

One exception: `checks/procurement.py` reads prices and stock through `export/bom.py`, so that a report and a buying
list never disagree.

Outside the package:

| Folder | Holds |
| --- | --- |
| `team/` | The team's profile and inventory. Plain files a student can edit. |
| `designs/` | Robot designs and the demonstration assemblies. |
| `vendor_cad/` | Downloaded manufacturer CAD. Never committed. |
| `docs/` | The brief, research reports and guides. |

## Rules that hold everywhere

**Units.** A bare number is mm, kg, N, N-m, degrees, rpm or seconds. Write `inch(1.5)` where inches enter.
A parameter in any other unit says so in its name.

**Axes.** Robot frame: +X forward, +Y left, +Z up, origin on the floor at the centre of the frame. This
matches WPILib.

**Interfaces.** Face interfaces point +Z *out of* the material and mate with their Z axes opposed. Axial
interfaces (shaft, bore) run +Z *along* the axis and mate with Z parallel.

**First join places, later joins are checked.** `mount` and `on_shaft` place a part the first time. Another
join on the same part is a claim. Validation measures how far it is from true. A second bearing that is
0.5 mm off the shaft line is reported, not quietly forced into line.

**Features are data.** A made part keeps a list of holes and cuts. CAD, drawings, hole tables and drill
guides all read it.

**Keys, not clocks.** A part's `key` is a hash of its parameters. Geometry files are named by that key plus
a hash of the building code and catalog data. Change one part and one part is rebuilt. Nothing is ever
stale and nothing needs clearing.

**Unknown is a value.** Missing data raises `MissingDataError`. Checks turn it into an `unresolved` finding,
and a report with anything unresolved is not OK.

**Say what the geometry is.** Every part reports a `Representation`: exact, vendor CAD, simplified,
envelope or incomplete. Reports and the viewer show it.

**The kernel loads late.** Importing `frccad` does not import build123d. Placement, mass roll-up of bought
parts, selection and most checks run without it.

## Levels of detail

| LOD | Geometry | Used for |
| --- | --- | --- |
| 0 `ENVELOPE` | Bounding box | Packaging, first-pass collision |
| 1 `MECHANICAL` | Real holes, shafts, faces and outside shape | Design, collision, drawings |
| 2 `DETAILED` | Manufacturer CAD when downloaded | Pictures, final STEP |

All three share coordinates and interfaces, so changing detail never moves anything. When vendor CAD is
missing, LOD 2 falls back to LOD 1 and says so.

## Interference in three stages

Bounding boxes, then triangle meshes (Manifold), then exact solids (Open CASCADE). A faceted shaft in a
faceted bore always overlaps by a sliver, so overlap is judged by its mean thickness, `2V/A`. Slivers
thinner than the mesh error are contact. Anything thicker is measured on the exact solids. Deliberate
overlaps (press fits, threads, gear teeth, soft wheels) are declared on the join and listed separately.

## Moving parts

A join can carry a `Joint` with limits. A joint can follow another with a ratio, which covers cascade
elevators and geared linkages. Each placed part knows the chain of joints that moves it. Parts with the
same chain move as one body, so motion checks skip pairs that never move relative to each other.
