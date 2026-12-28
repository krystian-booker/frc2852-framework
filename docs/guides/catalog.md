# Finding parts, and adding one

```sh
uv run frc-cad components search hex bearing        # every word must appear
uv run frc-cad components search --category pulley --maker "West Coast Products"
uv run frc-cad components show rev.bearing          # every number, every size, every source
```

`COMPONENT_COVERAGE.md` counts what is there and lists what nobody knows. From Python:

```python
from frccad.catalog.registry import component

bearing = component("rev.bearing")
print(bearing.option(part_number="REV-21-1915-PK4"))  # one size, as a row of the table
width = component("rev.pdh").value("mass")  # a number with its status, source and note, in kg
print(width.value, width.status, width.source)
```

`component(...).get("name")` gives the bare number, and raises `MissingDataError` when it is not known. Let that error
through: the checks turn it into "not checked". Never replace it with a likely number.

## How sure is a number?

| Status | Meaning |
|---|---|
| `manufacturer_verified` | The maker states it, on a page or drawing that is named |
| `measured_from_cad` | Measured in the maker's own CAD file |
| `calculated` | Worked out from numbers of the two kinds above |
| `estimated` | Our judgment. The note says what it is based on |
| `provisional` | Read in a second-hand source. Compare it with the maker before buying or cutting |
| `unknown` | Nobody has found it |

## Adding a part

1. Find the maker's own page, drawing or CAD file. A shop's or a forum's number is `provisional` at best.
2. Copy numbers **in the unit the source uses**. The framework converts them.
3. Add the record. This writes to the right file and refuses a record that breaks the rules:

   ```sh
   uv run python my_script.py
   ```

   with, in `my_script.py`:

   ```text
   from frccad.catalog.editing import editing

   with editing() as parts:
       parts.add({
           "id": "maker.short-name", "category": "bearing", "name": "...", "manufacturer": "...",
           "part_number": "...", "product_url": "https://...",
           "sources": {"s1": {"url": "https://...", "kind": "product_page", "retrieved": "2027-01-12"}},
           "values": {"mass": {"value": 23, "unit": "g", "status": "manufacturer_verified", "source": "s1"}},
           "unknown": ["dynamic_load_rating"],
       }, like="rev.bearing")
   ```

4. List what you could not find under `unknown`. That is useful: the reports show it, and somebody may measure it.
5. Run `uv run frc-cad components verify`, `uv run frc-cad docs` and `uv run frc-cad test tests/test_catalog.py`.

A family of sizes goes in `options`, one row for each size, with the unit in the name: `width_mm`, `bore`. Say
`options_complete: false` when the maker sells sizes that are not listed.

If a class in `frccad.parts` draws parts of that category, the new part works at once:
`Bearing(component_id="maker.short-name")`. If the design needs a new kind of part, read `docs/guides/writing-code.md`
and the examples in `src/frccad/parts/stock.py`.

## The makers' CAD

The shapes in this repository are our own simple ones, with the right size and holes. The makers' files are not ours
to give away. `uv run frc-cad components download --design demo_roller` gets them from the makers into `vendor_cad/`,
which Git ignores, and checks that each file is the one we expect. Then add `--maker-cad` to `render` or `export`.
